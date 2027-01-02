//! The tools, as an assistant uses them.

mod assistant;

use std::fs;
use std::path::Path;
use std::time::Duration;

use assistant::{Assistant, Said, patient};
use rmcp::model::{CallToolRequest, CallToolRequestParams, ClientRequest};
use rmcp::service::PeerRequestOptions;
use rustaerial_mcp::limits::Limits;
use rustaerial_session::{Change, Length, LoadRequest, Session, Speed};
use serde_json::{Value, json};

/// Longer than any test should take. It is no measure of speed.
const LONG: Duration = Duration::from_secs(600);

/// A ball that falls without a floor. Its steps are fast.
const BALL: &str = "<mujoco model='ball'><option timestep='0.001'/><worldbody>\
    <body name='ball'><freejoint/><geom size='0.1' mass='1'/></body></worldbody></mujoco>";

async fn assistant() -> Assistant {
    Assistant::new(patient()).await
}

fn number(value: &Value) -> f64 {
    value.as_f64().unwrap_or_else(|| panic!("{value} is no number"))
}

/// The one whose `path` is this.
fn of<'v>(list: &'v Value, path: &str) -> &'v Value {
    let mut all = list.as_array().unwrap().iter();
    all.find(|own| own["path"] == path).unwrap_or_else(|| panic!("no {path} in {list}"))
}

#[tokio::test]
async fn the_hover_throttle_of_the_example_is_found_with_the_tools_alone() {
    let assistant = assistant().await;
    let loaded = assistant.ask("load_model", json!({ "file": "quadrotor.xml" })).await;
    let hover = &loaded.data["hover_control"];
    assert_eq!(hover["unit"], "N");
    // A quarter of the weight for each rotor.
    let control = number(&hover["value"]);
    assert!((control - 1.2 * 9.81 / 4.0).abs() < 1e-6, "{hover}");
    let limits = json!({ "model": "model-1", "search": "actuator limit control" });
    let limits = assistant.ask("list_values", limits).await;
    assert!(limits.data["values_shown"]["of"].as_u64() > Some(0), "{}", limits.data);

    let set = json!([format!("actuator/*/control={control}")]);
    let arguments = json!({ "file": "quadrotor.xml", "set": set, "settle_rotors": true });
    assert_eq!(
        assistant.ask("load_model", arguments).await.words,
        "The model is loaded as model-2."
    );
    let flown = assistant.ask("run", json!({ "model": "model-2", "seconds": 2 })).await;
    assert!(flown.words.starts_with("The model flew for 2 s."), "{}", flown.words);
    let position = of(&flown.data["state_at_end"], "body/chassis/position");
    assert_eq!(position["unit"], "m");
    assert!((number(&position["value"][2]) - 1.0).abs() < 1e-3, "{position}");
}

#[tokio::test]
async fn values_are_found_and_changed() {
    let assistant = assistant().await;
    assistant.ask("load_model", json!({ "file": "quadrotor.xml", "copies": 2 })).await;
    let found = json!({ "model": "model-1", "search": "Front_Left speed", "path": "rotor" });
    let found = assistant.ask("list_values", found).await;
    let speed = of(&found.data["values"], "rotor/front_left/speed");
    assert_eq!((&speed["unit"], &speed["can_change"]), (&json!("rad/s"), &json!("always")));
    assert!(speed["about"].as_str().unwrap().len() > 5);
    for (path, expected) in
        [("simulation/steps", "never"), ("simulation/seed", "only at the start")]
    {
        let found = json!({ "model": "model-1", "path": path });
        let found = assistant.ask("list_values", found).await;
        let can_change = of(&found.data["values"], path)["can_change"].as_str().unwrap();
        assert!(can_change.starts_with(expected), "{path}: {can_change}");
    }

    // All of them, in parts, each once.
    let (mut from, mut paths) = (0, Vec::new());
    loop {
        let part = json!({ "model": "model-1", "from": from });
        let part = assistant.ask("list_values", part).await;
        for value in part.data["values"].as_array().unwrap() {
            paths.push(value["path"].as_str().unwrap().to_owned());
        }
        let Some(next) = part.data["values_shown"]["next"].as_u64() else { break };
        assert!(next > from);
        from = next;
    }
    let example = assistant.folder.path().join("quadrotor.xml");
    let session = Session::load(&LoadRequest::file(example)).unwrap();
    assert_eq!(paths, session.values().map(|info| info.path.clone()).collect::<Vec<_>>());

    let set = json!(["body/chassis/mass=1.5", "1:actuator/*/control=3"]);
    let changed = assistant.ask("set_values", json!({ "model": "model-1", "set": set })).await;
    assert_eq!(changed.data["changes"][0]["first"]["value"], 1.5);
    assert_eq!(changed.data["changes"][1]["values"], 4);
    assert_eq!(changed.data["changes"][1]["first"]["value"], 3.0);
    let control = |copy: u32| {
        let path = "actuator/m1/control";
        assistant.ask("list_values", json!({ "model": "model-1", "path": path, "copy": copy }))
    };
    assert_eq!(control(0).await.data["values"][0]["value"], 0.0);
    assert_eq!(control(1).await.data["values"][0]["value"], 3.0);

    // All or none.
    let set = json!(["body/chassis/mass=2", "body/chassis/mas=2"]);
    let refused = assistant.call("set_values", json!({ "model": "model-1", "set": set })).await;
    assert!(refused.is_error);
    let message = refused.data["message"].as_str().unwrap();
    assert!(message.contains("did you mean 'body/chassis/mass'"), "{message}");
    let mass = json!({ "model": "model-1", "path": "body/chassis/mass" });
    assert_eq!(assistant.ask("list_values", mass).await.data["values"][0]["value"], 1.5);

    // What can only change at the start says how.
    assistant.ask("run", json!({ "model": "model-1", "steps": 1 })).await;
    let set = json!({ "model": "model-1", "set": ["simulation/seed=7"] });
    assert!(assistant.call("set_values", set.clone()).await.is_error);
    let mut set = set;
    set["from_start"] = true.into();
    assert_eq!(assistant.ask("set_values", set).await.data["model"]["time_s"], 0.0);
}

/// An assistant changes the wind between two parts of a flight, and the gust starts by its name.
#[tokio::test]
async fn the_wind_changes_during_a_flight() {
    let assistant = assistant().await;
    let model = fs::read_to_string(assistant.folder.path().join("quadrotor.xml")).unwrap();
    let model = model.replace(
        "<aerial version=\"1\">",
        "<aerial version=\"1\"><wind><gust name=\"side\" velocity=\"0 6 0 m/s\" rise=\"0.05 s\" hold=\"1 s\" \
         begin=\"waits\"/></wind>",
    );
    fs::write(assistant.folder.path().join("windy.xml"), model).unwrap();
    let control = "actuator/*/control=2.943";
    let load = json!({ "file": "windy.xml", "set": [control], "settle_rotors": true });
    assistant.ask("load_model", load).await;
    let mut winds = Vec::new();
    for set in
        [json!(["air/wind=0 0 0"]), json!(["air/wind=5 0 0"]), json!(["gust/side/running=true"])]
    {
        assistant.ask("set_values", json!({ "model": "model-1", "set": set })).await;
        assistant.ask("run", json!({ "model": "model-1", "seconds": 0.1 })).await;
        let wind = json!({ "model": "model-1", "path": "body/chassis/wind" });
        let wind = assistant.ask("list_values", wind).await;
        winds.push(of(&wind.data["values"], "body/chassis/wind")["value"].clone());
    }
    for (found, expected) in winds.iter().zip([[0.0, 0.0], [5.0, 0.0], [5.0, 6.0]]) {
        for (axis, expected) in expected.into_iter().enumerate() {
            assert!((number(&found[axis]) - expected).abs() < 1e-9, "{winds:?}");
        }
    }
}

/// A run in two parts gives the bits of the session, in the state and in every curve.
#[tokio::test]
async fn a_run_has_the_numbers_of_the_session() {
    let assistant = assistant().await;
    let set = ["actuator/m1/control=2.9", "actuator/m2/control=3", "actuator/m3/control=2.95"];
    let load = json!({ "file": "quadrotor.xml", "set": set, "seed": 5 });
    assistant.ask("load_model", load).await;
    let path = assistant.folder.path().join("quadrotor.xml");
    let changes = set.map(|text| Change::from_text(text).unwrap()).to_vec();
    let mut session =
        Session::load(&LoadRequest { changes, seed: 5, ..LoadRequest::file(path) }).unwrap();

    for (part, steps) in [(1, 150), (2, 77)] {
        let request = json!({ "model": "model-1", "steps": steps, "rate_hz": 500 });
        let flown = assistant.ask("run", request).await;
        let result = format!("result-{part}");
        let height =
            json!({ "result": result, "values": ["body/*/position/z"], "full": true, "points": 9 });
        let shown = assistant.ask("read_result", height).await;
        let mut rows = Vec::new();
        for step in 0..=steps {
            if step > 0 {
                session.run(Length::Steps(1), Speed::Fast).unwrap();
            }
            rows.push(json!([session.time(), session.read("body/chassis/position/z", 0).unwrap()]));
        }
        // The text of a number has all of its bits.
        assert!(shown.text.contains(&json!(rows).to_string()), "{}", shown.text);
        for reading in session.present_state(0).unwrap() {
            let info = &reading.info;
            let expected = json!({ "path": info.path, "unit": info.unit, "value": reading.data });
            assert!(flown.text.contains(&expected.to_string()), "{expected}");
        }
    }
}

/// The control system of an aircraft gets its commands like any value, and one channel can be
/// replaced.
#[tokio::test]
async fn an_aircraft_with_a_control_system_is_flown() {
    let assistant = assistant().await;
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/aircraft/courier");
    for file in ["courier.xml", "launch.xml", "Engines/motor.xml", "Engines/propeller.xml"] {
        let to = assistant.folder.path().join("courier").join(file);
        fs::create_dir_all(to.parent().unwrap()).unwrap();
        fs::copy(examples.join(file), to).unwrap();
    }
    let load = json!({
        "file": "courier/courier.xml", "keyframe": "launch", "copies": 2,
        "set": ["1:hold/roll-rad=0.4"]
    });
    assistant.ask("load_model", load).await;
    let search = json!({ "model": "model-1", "path": "hold", "search": "is-on" });
    let found = assistant.ask("list_values", search).await;
    assert_eq!(of(&found.data["values"], "hold/pitch-is-on")["can_change"], "always");
    let run = json!({ "model": "model-1", "seconds": 10 });
    assistant.ask("run", run.clone()).await;
    let values = async |copy: u32, path: &str| {
        let one = json!({ "model": "model-1", "path": path, "copy": copy });
        number(&assistant.ask("list_values", one).await.data["values"][0]["value"])
    };
    assert!(values(0, "attitude/phi-rad").await.abs() < 0.03);
    assert!((values(1, "attitude/phi-rad").await - 0.4).abs() < 0.03);
    let set = json!(["hold/pitch-is-on=0", "fcs/elevator-pos-rad=0.05"]);
    assistant.ask("set_values", json!({ "model": "model-1", "set": set })).await;
    assistant.ask("run", run).await;
    assert!((values(0, "fcs/elevator-pos-rad").await - 0.05).abs() < 1e-12);
    assert!((values(1, "attitude/phi-rad").await - 0.4).abs() < 0.05);
}

/// A pendulum with a push, whose curve has its smallest and largest number on the way.
const PENDULUM: &str = "<mujoco><option timestep='0.002'/><worldbody><body name='arm'>\
    <joint name='hinge' axis='0 1 0'/><geom size='0.1' mass='1' pos='0 0 -1'/></body></worldbody>\
    </mujoco>";

/// Calculates what a curve says from all of its rows.
#[tokio::test]
async fn a_curve_says_what_its_rows_have() {
    let assistant = assistant().await;
    assistant.write("arm.xml", PENDULUM);
    let set = json!([
        "joint/hinge/position=0.3",
        "0:joint/hinge/velocity=0.5",
        "1:joint/hinge/velocity=-0.7"
    ]);
    assistant.ask("load_model", json!({ "file": "arm.xml", "copies": 2, "set": set })).await;
    let run = json!({ "model": "model-1", "seconds": 3.4, "values": ["joint/hinge/position"] });
    assistant.ask("run", run).await;
    let mut curves = Vec::new();
    for (copy, start, end) in [(0, 0.0, 9.0), (1, 0.0, 9.0), (1, 0.15, 3.05)] {
        let part = json!({ "result": "result-1", "copy": copy, "start_s": start, "end_s": end });
        let curve = assistant.ask("read_result", part.clone()).await.data["curves"][0].clone();
        let mut full = part;
        full["full"] = true.into();
        let full = assistant.ask("read_result", full).await;
        let rows: Vec<[f64; 2]> =
            serde_json::from_value(full.data["table"].clone()).expect("two numbers in each row");
        assert_eq!(full.data["rows"], rows.len(), "all rows fit into one answer");
        let (first, last) = (rows[0], rows[rows.len() - 1]);
        let min = rows.iter().fold(first, |min, row| if row[1] < min[1] { *row } else { min });
        let max = rows.iter().fold(first, |max, row| if row[1] > max[1] { *row } else { max });
        for ([time, number], names) in [
            (min, ["min_at_s", "min"]),
            (max, ["max_at_s", "max"]),
            // These have no time of their own.
            ([first[0], first[1]], ["", "first"]),
            ([last[0], last[1]], ["", "last"]),
        ] {
            assert_eq!(curve[names[1]], number, "{names:?} {curve}");
            assert!(names[0].is_empty() || curve[names[0]] == time, "{names:?} {curve}");
        }
        assert!(min[0] > first[0] && min[0] < last[0] && max[0] > first[0] && max[0] < last[0]);
        assert_ne!(first[1], last[1]);
        #[allow(clippy::cast_precision_loss, reason = "there are a few hundred")]
        let mean = rows.iter().map(|row| row[1]).sum::<f64>() / rows.len() as f64;
        // Both add the numbers up in different ways.
        assert!((number(&curve["mean"]) - mean).abs() < 1e-14, "{mean} {curve}");
        assert!(mean.abs() > 1e-3, "{mean}");
        curves.push(curve);
    }
    assert!(curves[0] != curves[1] && curves[1] != curves[2]);
}

#[tokio::test]
async fn strict_refuses_what_only_has_a_warning() {
    let assistant = assistant().await;
    let example = fs::read_to_string(assistant.folder.path().join("quadrotor.xml")).unwrap();
    let warns = example.replace("<option ", "<option ls_iterations=\"7\" noslip_iterations=\"5\" ");
    assistant.write("warns.xml", &warns);
    for tool in ["check_model", "load_model"] {
        let said = assistant.ask(tool, json!({ "file": "warns.xml" })).await;
        let warnings = said.data["warnings"].clone();
        assert_eq!(warnings.as_array().unwrap().len(), 1, "{}", said.data);
        let refused = assistant.call(tool, json!({ "file": "warns.xml", "strict": true })).await;
        assert!(refused.is_error, "{}", refused.words);
        // The same words, as an error, like those of the command line.
        let warning = warnings[0].as_str().unwrap();
        assert_eq!(refused.data["problems"][0], warning.replace(": warning: ", ": error: "));
    }
}

#[tokio::test]
async fn a_run_from_the_start_is_the_first_one_again() {
    let assistant = assistant().await;
    let set = json!(["actuator/m1/control=2.9", "actuator/m2/control=3"]);
    assistant.ask("load_model", json!({ "file": "quadrotor.xml", "set": set })).await;
    let mut run = json!({ "model": "model-1", "seconds": 0.3 });
    let first = assistant.ask("run", run.clone()).await;
    let second = assistant.ask("run", run.clone()).await;
    assert_eq!(second.data["run"]["start_s"], first.data["run"]["end_s"]);
    assert_ne!(second.data["state_at_end"], first.data["state_at_end"]);
    run["from_start"] = true.into();
    let again = assistant.ask("run", run).await;
    assert_eq!(again.data["run"]["start_s"], 0.0);
    assert_eq!(again.data["state_at_end"], first.data["state_at_end"]);
    let curves = async |result: &str| {
        let read = json!({ "result": result, "values": ["body"] });
        assistant.ask("read_result", read).await.data["curves"].clone()
    };
    assert_eq!(curves("result-3").await, curves("result-1").await);
}

/// Somebody who does what `how` says gets a vehicle that hovers, also after changes.
#[tokio::test]
async fn the_hover_control_can_be_used_as_its_answer_says() {
    let assistant = assistant().await;
    assistant.ask("load_model", json!({ "file": "quadrotor.xml", "copies": 2 })).await;
    let change = "body/chassis/mass=2";
    let changed = assistant.ask("set_values", json!({ "model": "model-1", "set": [change] })).await;
    let hover = &changed.data["hover_control"];
    let how = hover["how"].as_str().unwrap();
    let (_, value) = how.split_once("\"actuator/*/control=").unwrap();
    let value = value.split_once('"').unwrap().0;
    assert!(how.contains("give all other changes again") && how.contains("for copy 0"), "{how}");
    assert_eq!(value, hover["value"].to_string());
    let set = json!([change, format!("actuator/*/control={value}")]);
    let load = json!({ "file": "quadrotor.xml", "set": set, "settle_rotors": true });
    let alone = assistant.ask("load_model", load).await;
    let how = |answer: &Said| answer.data["hover_control"]["how"].as_str().unwrap().to_owned();
    assert!(how(&alone).contains("have this value already"), "{}", how(&alone));
    let flown = assistant.ask("run", json!({ "model": "model-2", "seconds": 2 })).await;
    let position = of(&flown.data["state_at_end"], "body/chassis/position");
    assert!((number(&position["value"][2]) - 1.0).abs() < 1e-3, "{position}");
    // After one motor has failed, the value is no advice for the other three.
    let failed = json!({ "model": "model-2", "set": ["actuator/m3/control=0"] });
    let failed = how(&assistant.ask("set_values", failed).await);
    assert!(failed.contains("3 of 4 have now") && !failed.contains("copy 0"), "{failed}");
}

/// A client hears at once that an older model had to go.
#[tokio::test]
async fn a_model_that_makes_room_is_named() {
    let assistant = assistant().await;
    let load = json!({ "file": "quadrotor.xml" });
    for _ in 0..8 {
        let loaded = assistant.ask("load_model", load.clone()).await;
        assert!(loaded.data.get("no_longer_kept").is_none());
    }
    let ninth = assistant.ask("load_model", load).await;
    assert_eq!(ninth.data["no_longer_kept"], json!(["model-1"]));
}

/// For JSON Schema, 5.0 is a whole number.
#[tokio::test]
async fn whole_numbers_can_be_written_with_a_point() {
    let assistant = assistant().await;
    let load = json!({ "file": "quadrotor.xml", "copies": 2.0, "seed": 3.0 });
    assert_eq!(assistant.ask("load_model", load).await.data["model"]["copies"], 2);
    let run = json!({ "model": "model-1", "steps": 5.0, "rate_hz": 500.0 });
    assert_eq!(assistant.ask("run", run).await.data["run"]["steps"], 5);
    for wrong in [json!(5.5), json!(-5.0), json!(1e300), json!("5")] {
        let refused = assistant.call("run", json!({ "model": "model-1", "steps": wrong })).await;
        let message = refused.data["message"].as_str().unwrap();
        assert!(message.contains("expected a whole number from 0"), "{message}");
        assert_eq!(refused.data["argument"], "steps");
    }
}

#[tokio::test]
async fn a_hundred_thousand_rows_are_short_and_complete() {
    let assistant = assistant().await;
    assistant.write("ball.xml", BALL);
    assistant.ask("load_model", json!({ "file": "ball.xml" })).await;
    let run = json!({
        "model": "model-1", "steps": 99_999, "rate_hz": 1000,
        "values": ["body/ball/position", "body/ball/velocity"],
    });
    let flown = assistant.ask("run", run).await;
    assert_eq!(flown.data["curves"]["rows"], 100_000);

    let short = assistant.ask("read_result", json!({ "result": "result-1" })).await;
    assert_eq!(short.data["rows"], 100_000);
    assert!(short.words.contains("`full`"), "{}", short.words);
    let height = of(&short.data["curves"], "body/ball/position/z");
    assert_eq!(height["is_thinned"], true);
    let points = height["points"].as_array().unwrap();
    assert!((4..=30).contains(&points.len()), "{}", points.len());
    assert_eq!((&points[0], &height["max"]), (&json!([0.0, 0.0]), &json!(0.0)));
    assert_eq!(points.last().unwrap(), &json!([99.999, height["min"]]));

    // A part in the middle, with every digit.
    let part = json!({
        "result": "result-1", "values": ["body/ball/velocity/z"], "full": true,
        "start_s": 50, "end_s": 52,
    });
    let mut session = Session::load(&LoadRequest::text(BALL)).unwrap();
    session.run(Length::Steps(50_000), Speed::Fast).unwrap();
    let (mut from, mut calls) = (0, 0);
    while from < 2001 {
        let mut part = part.clone();
        part["from"] = from.into();
        let shown = assistant.ask("read_result", part).await;
        assert_eq!(shown.data["rows"], 2001);
        assert_eq!(
            shown.data["columns"][1],
            json!({ "path": "body/ball/velocity/z", "unit": "m/s" })
        );
        let mut rows = Vec::new();
        for _ in shown.data["table"].as_array().unwrap() {
            rows.push(json!([session.time(), session.read("body/ball/velocity/z", 0).unwrap()]));
            session.step(1).unwrap();
            from += 1;
        }
        assert!(shown.text.contains(&json!(rows).to_string()));
        calls += 1;
    }
    assert!((2..10).contains(&calls), "{calls}");
}

/// The result has so many columns and rows that memory ends. With a rate it is refused, and
/// without one there are fewer rows.
#[tokio::test]
async fn curves_have_a_limit() {
    let mut limits = patient();
    (limits.result_bytes, limits.results) = (24_000, 2);
    let assistant = Assistant::new(limits).await;
    assistant.write("ball.xml", BALL);
    assistant.ask("load_model", json!({ "file": "ball.xml" })).await;
    let mut run = json!({ "model": "model-1", "steps": 2000, "values": ["body/ball/position/z"] });
    let flown = assistant.ask("run", run.clone()).await;
    assert_eq!(
        (&flown.data["curves"]["rows"], &flown.data["curves"]["row_every_s"]),
        (&json!(201), &json!(0.01))
    );
    assert_eq!(flown.data["curves"]["rows_were_given_up"], false);
    let save = |result: &str| {
        let file = format!("{result}.csv");
        assistant.ask("save_result", json!({ "result": result, "file": file }))
    };
    assert_eq!(save("result-1").await.words, "The result is written to `file`.");
    // Without a rate, a longer run has fewer, and says so.
    let long = json!({ "model": "model-1", "steps": 20_000, "values": ["body/ball/position/z"],
                       "from_start": true });
    let long = assistant.ask("run", long).await;
    let curves = &long.data["curves"];
    assert_eq!(
        (&curves["row_every_s"], &curves["rows_were_given_up"]),
        (&json!(0.04), &json!(true))
    );
    assert!(long.words.contains("rows were given up"), "{}", long.words);
    let saved = save("result-2").await;
    assert!(saved.words.contains("fewer rows than a recording"), "{}", saved.words);
    assert_eq!(saved.data["rows"], curves["rows"]);
    run["rate_hz"] = 1000.into();
    let refused = assistant.call("run", run.clone()).await;
    let message = refused.data["message"].as_str().unwrap();
    assert!(message.contains("2001 rows") && message.contains("a lower rate"), "{message}");
    // The model is where it was, and is not blocked.
    run["steps"] = 999.into();
    assert_eq!(assistant.ask("run", run.clone()).await.data["run"]["start_s"], 20.0);

    // Only two are kept.
    assistant.ask("run", run).await;
    let gone = assistant.call("read_result", json!({ "result": "result-1" })).await;
    assert!(gone.is_error && gone.words.contains("only the last 2 are kept"), "{}", gone.words);
    assert_eq!(gone.data["known"], json!(["result-3", "result-4"]));
}

/// A time from one answer finds its row again, whatever its digits are.
#[tokio::test]
async fn times_can_be_given_back() {
    let assistant = assistant().await;
    assistant.write("ball.xml", &BALL.replace("0.001", "0.0007"));
    assistant.ask("load_model", json!({ "file": "ball.xml" })).await;
    let run = json!({ "model": "model-1", "steps": 200, "values": ["body/ball/position/z"],
                      "rate_hz": 1.0 / 0.0007 });
    assistant.ask("run", run).await;
    let all = json!({ "result": "result-1", "full": true });
    let all = assistant.ask("read_result", all).await;
    let rows = all.data["table"].as_array().unwrap();
    assert_eq!(rows.len(), 201);
    for row in rows {
        let one = json!({ "result": "result-1", "full": true, "start_s": row[0], "end_s": row[0] });
        assert_eq!(assistant.ask("read_result", one).await.data["table"], json!([row]));
    }
}

/// Loads within a very short time limit, on a machine of any speed.
async fn load_somehow(assistant: &Assistant, file: &str) {
    let waiting =
        async { while assistant.call("load_model", json!({ "file": file })).await.is_error {} };
    tokio::time::timeout(LONG, waiting).await.unwrap();
}

#[tokio::test]
async fn an_endless_run_returns_what_it_has() {
    let mut limits = Limits::default();
    limits.call_time = Duration::from_millis(300);
    let assistant = Assistant::new(limits).await;
    assistant.write("ball.xml", BALL);
    load_somehow(&assistant, "ball.xml").await;
    let endless = json!({ "model": "model-1", "steps": 9_000_000_000_000_u64 });
    let stopped = assistant.ask("run", endless).await;
    assert!(stopped.words.starts_with("INCOMPLETE: the run was stopped after 0.3 s"));
    let run = &stopped.data["run"];
    assert_eq!((&run["is_complete"], &run["end"]), (&json!(false), &json!("paused")));
    let [made, left] = ["steps", "steps_left"].map(|name| run[name].as_u64().unwrap());
    assert_eq!(made + left, 9_000_000_000_000);
    // It can be read, and still says so.
    let read = assistant.ask("read_result", json!({ "result": "result-1" })).await;
    assert_eq!(read.data["run"]["is_complete"], false);
    // It goes on from there.
    let on = assistant.ask("run", json!({ "model": "model-1", "steps": 1 })).await;
    assert_eq!(on.data["run"]["start_s"], run["end_s"]);
}

#[tokio::test]
async fn a_cancelled_run_leaves_the_model_usable() {
    let assistant = assistant().await;
    assistant.write("ball.xml", BALL);
    assistant.ask("load_model", json!({ "file": "ball.xml" })).await;
    let endless = json!({ "model": "model-1", "steps": 9_000_000_000_000_u64 });
    let send = async || {
        let arguments = endless.as_object().unwrap().clone();
        let request = CallToolRequestParams::new("run").with_arguments(arguments);
        let request = ClientRequest::CallToolRequest(CallToolRequest::new(request));
        let options = PeerRequestOptions::no_options();
        assistant.client.send_cancellable_request(request, options).await.unwrap()
    };
    let list = json!({ "model": "model-1", "path": "simulation/time" });
    let is_busy = async || assistant.call("list_values", list.clone()).await.is_error;
    let mut running = send().await;
    let begun = async {
        while !is_busy().await {
            // A list that is being made when the run arrives also refuses it. Nobody cancels what
            // has an answer, so it is asked for again.
            if running.rx.try_recv().is_ok() {
                running = send().await;
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    };
    tokio::time::timeout(LONG, begun).await.unwrap();
    running.cancel(None).await.unwrap();
    let ended = async {
        while is_busy().await {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    };
    tokio::time::timeout(LONG, ended).await.unwrap();
    // Nothing is kept of it, and the next run can begin.
    let next = assistant.ask("run", json!({ "model": "model-1", "steps": 1 })).await;
    assert!(next.words.contains("result-1"), "{}", next.words);
}

#[tokio::test]
async fn a_failed_simulation_says_when_and_why() {
    let assistant = assistant().await;
    assistant.write("ball.xml", BALL);
    let load = json!({ "file": "ball.xml", "copies": 2, "set": ["1:body/ball/velocity/x=1e308"] });
    assistant.ask("load_model", load).await;
    let flown = assistant.ask("run", json!({ "model": "model-1", "seconds": 100 })).await;
    let failures = flown.data["run"]["failures"].as_array().unwrap();
    assert_eq!(failures.len(), 1, "{}", flown.data);
    assert_eq!(failures[0]["copy"], 1);
    assert!(failures[0]["time_s"].is_number() && failures[0]["not_finite"].is_string());
    assert!(flown.words.contains("Copies failed"), "{}", flown.words);
}

/// Corrects a file by the messages alone: it knows nothing about models, and looks at a line
/// only because a message names it.
#[tokio::test]
async fn a_faulty_model_is_corrected_from_the_errors() {
    let assistant = assistant().await;
    let good = fs::read_to_string(assistant.folder.path().join("quadrotor.xml")).unwrap();
    let mistakes = [
        ("<default>", "<defualt>"),
        ("</default>", "</defualt>"),
        ("resistance=\"0.012\"", "resistanse=\"0.012\""),
        ("diameter=\"0.24\"", "diametr=\"0.24\""),
        ("actuator=\"m2\"", "actuator=\"m22\""),
        ("body=\"chassis\" area", "body=\"chasis\" area"),
        ("<freejoint/>", "<frejoint/>"),
        ("mass=\"1.2\"", "mas=\"1.2\""),
        ("site=\"s3\" gear", "site=\"s33\" gear"),
        ("<gyro name", "<gyroo name"),
    ];
    let mut bad = good.clone();
    for (right, wrong) in mistakes {
        assert_eq!(bad.matches(right).count(), 1, "{right}");
        bad = bad.replace(right, wrong);
    }
    assistant.write("quadrotor.xml", &bad);
    let mut calls = 0;
    loop {
        let checked = assistant.call("check_model", json!({ "file": "quadrotor.xml" })).await;
        if !checked.is_error {
            break;
        }
        calls += 1;
        assert!(calls <= 2 * mistakes.len(), "{}", checked.data);
        let problems = checked.data["problems"].as_array().unwrap();
        let mut texts = problems.iter().map(|problem| problem.as_str().unwrap());
        let text = texts.find(|text| text.contains("did you mean"));
        let text = text.unwrap_or_else(|| panic!("nothing says what to do: {}", checked.data));
        let mut places = text.splitn(4, ':');
        let file = places.next().unwrap();
        let line: usize = places.next().unwrap().parse().unwrap();
        // What is wrong and what was meant are the last two in quotes, or the element.
        let quoted: Vec<_> = text.split('\'').skip(1).step_by(2).collect();
        let meant = quoted[quoted.len() - 1];
        let wrong = match quoted.len() {
            1 => text.split(['<', '>']).nth(1).unwrap(),
            count => quoted[count - 2],
        };
        let shown = json!({ "file": file, "from": line - 1 });
        let shown = assistant.ask("read_model_file", shown).await;
        assert_eq!(shown.data["lines"][0]["line"], line);
        let old = shown.data["lines"][0]["text"].as_str().unwrap();
        assert!(old.contains(wrong), "{text}: {old}");
        let edit = json!({ "old": old, "new": old.replace(wrong, meant) });
        assistant.ask("edit_model_file", json!({ "file": file, "edits": [edit] })).await;
        // The other end of an element.
        let other = json!([{ "old": format!("</{wrong}>"), "new": format!("</{meant}>") }]);
        assistant.call("edit_model_file", json!({ "file": file, "edits": other })).await;
    }
    let now = fs::read_to_string(assistant.folder.path().join("quadrotor.xml")).unwrap();
    assert_eq!(now, good);
}

#[tokio::test]
async fn files_are_found() {
    let assistant = assistant().await;
    let folder = assistant.folder.path();
    fs::create_dir_all(folder.join("parts/deep")).unwrap();
    for name in ["parts/deep/wing.obj", "parts/table.csv", ".hidden", "ball.xml"] {
        assistant.write(name, "12345");
    }
    let outside = tempfile::tempdir().unwrap();
    fs::write(outside.path().join("secret.xml"), "secret").unwrap();
    #[cfg(unix)]
    for (target, name) in [("", "link"), ("secret.xml", "link.xml")] {
        std::os::unix::fs::symlink(outside.path().join(target), folder.join(name)).unwrap();
    }
    let names = |said: &Said| -> Vec<String> {
        let files = said.data["files"].as_array().unwrap();
        files.iter().map(|file| file["file"].as_str().unwrap().replace('\\', "/")).collect()
    };
    let all = assistant.ask("list_files", json!({})).await;
    assert_eq!(
        names(&all),
        ["ball.xml", "parts/deep/wing.obj", "parts/table.csv", "quadrotor.xml"]
    );
    assert_eq!(all.data["files"][0]["size_bytes"], 5);
    let some = assistant.ask("list_files", json!({ "folder": "parts" })).await;
    assert_eq!(names(&some), ["parts/deep/wing.obj", "parts/table.csv"]);
    for refused in ["link", "..", "parts/../..", "/", "ball.xml"] {
        let refused = assistant.call("list_files", json!({ "folder": refused })).await;
        assert!(refused.is_error && !refused.text.contains("secret"), "{}", refused.data);
    }
}

/// Some programs write a model without line ends.
#[tokio::test]
async fn a_model_in_one_line_can_be_read_and_corrected() {
    let assistant = assistant().await;
    let example = fs::read_to_string(assistant.folder.path().join("quadrotor.xml")).unwrap();
    let line = example.replace('\n', " ").replace("mass=\"1.2\"", "mas=\"1.2\"");
    assistant.write("line.xml", &format!("{line}\nend"));
    let shown = assistant.ask("read_model_file", json!({ "file": "line.xml" })).await;
    assert_eq!(shown.words, "The file has 2 lines.");
    let (mut text, mut column) = (String::new(), 1);
    let pieces = shown.data["lines"].as_array().unwrap();
    for piece in &pieces[..pieces.len() - 1] {
        assert_eq!((&piece["line"], &piece["column"]), (&json!(1), &json!(column)));
        text.push_str(piece["text"].as_str().unwrap());
        column = text.chars().count() + 1;
    }
    assert_eq!(text, line);
    assert_eq!(pieces[pieces.len() - 1], json!({ "line": 2, "text": "end" }));
    let edits = json!([{ "old": "mas=", "new": "mass=" }, { "old": "\nend", "new": "" }]);
    assistant.ask("edit_model_file", json!({ "file": "line.xml", "edits": edits })).await;
    assistant.ask("check_model", json!({ "file": "line.xml" })).await;
}

#[tokio::test]
async fn files_are_changed_only_as_told() {
    let assistant = assistant().await;
    let read = |name: &str| fs::read_to_string(assistant.folder.path().join(name)).unwrap();
    let new = json!({ "file": "new.xml", "text": BALL });
    assistant.ask("write_model_file", new.clone()).await;
    assert_eq!(read("new.xml"), BALL);
    let again = assistant.call("write_model_file", new).await;
    let message = again.data["message"].as_str().unwrap();
    assert!(message.contains("exists already"), "{message}");
    let other = json!({ "file": "new.xml", "text": "<mujoco/>", "overwrite": true });
    assistant.ask("write_model_file", other).await;
    assert_eq!(read("new.xml"), "<mujoco/>");
    for file in ["run.sh", ".bashrc", "xml", "model.xml.exe", "", "../new.xml", "/etc/new.xml"] {
        let refused = json!({ "file": file, "text": "x", "overwrite": true });
        assert!(assistant.call("write_model_file", refused).await.is_error, "{file}");
        let refused = assistant.call("read_model_file", json!({ "file": file })).await;
        assert!(refused.is_error, "{file}");
    }
    assert!(!assistant.folder.path().join("run.sh").exists());

    // Lines that end as on Windows stay so.
    assistant.write("lines.xml", "<a>\r\n  <b/>\r\n  <b/>\r\n</a>\r\n");
    let edit = |edits: Value| {
        assistant.call("edit_model_file", json!({ "file": "lines.xml", "edits": edits }))
    };
    let done = edit(json!([{ "old": "<a>\n  <b/>", "new": "<a>\n  <c/>\n" }])).await;
    assert!(!done.is_error, "{}", done.words);
    assert_eq!(read("lines.xml"), "<a>\r\n  <c/>\r\n\r\n  <b/>\r\n</a>\r\n");
    // All or none.
    for (edits, expected) in [
        (json!([{ "old": "<c/>", "new": "<d/>" }, { "old": "<e/>", "new": "" }]), "Edit 2"),
        (json!([{ "old": "<", "new": "" }]), "4 times"),
        (json!([{ "old": "", "new": "" }]), "empty `old`"),
        (json!([]), "from 1 to 100"),
    ] {
        let refused = edit(edits).await;
        assert!(refused.is_error && refused.words.contains(expected), "{}", refused.words);
    }
    assert_eq!(read("lines.xml"), "<a>\r\n  <c/>\r\n\r\n  <b/>\r\n</a>\r\n");
    let files = fs::read_dir(assistant.folder.path()).unwrap().count();
    assert_eq!(files, 3, "something was left behind");
}

#[tokio::test]
async fn results_and_conversions_go_only_where_they_may() {
    let assistant = assistant().await;
    let folder = assistant.folder.path().to_owned();
    assistant.write("ball.xml", BALL);
    assistant.ask("load_model", json!({ "file": "ball.xml" })).await;
    assistant.ask("run", json!({ "model": "model-1", "steps": 10 })).await;
    for name in ["flight.csv", "flight.parquet"] {
        let save = json!({ "result": "result-1", "file": name });
        let saved = assistant.ask("save_result", save.clone()).await;
        assert_eq!(saved.data["rows"], 2);
        let size = fs::metadata(folder.join(name)).unwrap().len();
        assert!(size > 100);
        assert!(assistant.call("save_result", save.clone()).await.is_error);
        let mut save = save;
        save["overwrite"] = true.into();
        assistant.ask("save_result", save).await;
        assert_eq!(fs::metadata(folder.join(name)).unwrap().len(), size);
    }
    let outside = tempfile::tempdir().unwrap();
    let outside = |name: &str| outside.path().join(name).to_str().unwrap().to_owned();
    for (tool, arguments) in [
        ("save_result", json!({ "result": "result-1", "file": outside("a.csv") })),
        ("save_result", json!({ "result": "result-1", "file": "../a.csv" })),
        ("save_result", json!({ "result": "result-1", "file": "a.xml" })),
        ("convert_model", json!({ "file": "ball.xml", "to": "plain", "output": outside("a.xml") })),
        ("convert_model", json!({ "file": "ball.xml", "to": "plain", "output": "a.sh" })),
        ("convert_model", json!({ "file": "ball.xml", "to": "plain", "output": "ball.xml" })),
        ("convert_model", json!({ "file": "ball.xml", "to": "plain", "output": "flight.csv" })),
        ("convert_model", json!({ "file": "ball.xml", "to": "plain" })),
        (
            "convert_model",
            json!({ "file": "ball.xml", "to": "plain", "output": "a.xml", "in_place": true }),
        ),
        ("render_image", json!({ "model": "model-1", "file": outside("a.png") })),
        ("render_image", json!({ "model": "model-1", "file": "flight.csv", "overwrite": true })),
    ] {
        assert!(assistant.call(tool, arguments.clone()).await.is_error, "{tool} {arguments}");
    }
    assert!(!Path::new(&outside("a.csv")).exists() && !Path::new(&outside("a.xml")).exists());
    assert_eq!(fs::read_to_string(folder.join("ball.xml")).unwrap(), BALL);
    let convert = json!({ "file": "quadrotor.xml", "to": "plain", "output": "plain.xml" });
    let converted = assistant.ask("convert_model", convert).await;
    assert_eq!(converted.data["written"], json!(["plain.xml"]));
    assistant.ask("check_model", json!({ "file": "plain.xml" })).await;
    let back = json!({ "file": "plain.xml", "to": "plain", "in_place": true });
    assert!(assistant.ask("convert_model", back).await.words.contains("nothing changed"));
    // A part of a model can have any name, and is changed in place with it.
    fs::rename(folder.join("plain.xml"), folder.join("part.txt")).unwrap();
    assistant.write("main.xml", "<mujoco><include file='part.txt'/></mujoco>");
    let convert = json!({ "file": "main.xml", "to": "portable", "in_place": true });
    let converted = assistant.ask("convert_model", convert).await;
    assert_eq!(converted.data["written"], json!(["part.txt"]));
}

/// A table of a propeller is a file of the model, and ends like a recording.
#[tokio::test]
async fn a_result_never_replaces_a_file_of_its_model() {
    let assistant = assistant().await;
    let table = "J,CT,CP\n0,0.11,0.045\n0.5,0.05,0.03\n1,0,0.01\n";
    assistant.write("propeller.csv", table);
    let example = fs::read_to_string(assistant.folder.path().join("quadrotor.xml")).unwrap();
    let with_table = example.replace("ct=\"0.11\" cp=\"0.045\" ", "").replace(
        "<motor kv",
        "<table name=\"C_THRUST\" file=\"propeller.csv\"/>\
         <table name=\"C_POWER\" file=\"propeller.csv\"/><motor kv",
    );
    assistant.write("table.xml", &with_table);
    assistant.ask("load_model", json!({ "file": "table.xml" })).await;
    assistant.ask("run", json!({ "model": "model-1", "steps": 1 })).await;
    let save = json!({ "result": "result-1", "file": "propeller.csv", "overwrite": true });
    let refused = assistant.call("save_result", save).await;
    let message = refused.data["message"].as_str().unwrap();
    assert!(message.contains("belongs to the model"), "{message}");
    let now = fs::read_to_string(assistant.folder.path().join("propeller.csv")).unwrap();
    assert_eq!(now, table);
}

#[tokio::test]
async fn a_picture_is_drawn_or_the_answer_says_why_not() {
    let assistant = assistant().await;
    assistant.ask("load_model", json!({ "file": "quadrotor.xml" })).await;
    let draw = json!({ "model": "model-1", "width": 320, "height": 180, "file": "drone.png" });
    let drawn = assistant.call("render_image", draw.clone()).await;
    let file = assistant.folder.path().join("drone.png");
    let is_missing = |said: &Said| {
        said.is_error && said.words == "This computer cannot draw pictures. Everything else works."
    };
    if is_missing(&drawn) {
        assert!(std::env::var_os("REQUIRE_GPU").is_none(), "{}", drawn.data);
        assert!(!file.exists());
    } else {
        assert!(!drawn.is_error, "{} {}", drawn.words, drawn.data);
        // The first bytes of every PNG file, in base64.
        assert!(drawn.picture.unwrap().starts_with("iVBORw0KGgo"));
        assert!(fs::read(&file).unwrap().starts_with(b"\x89PNG"));
        let again = assistant.call("render_image", draw).await;
        assert!(again.data["message"].as_str().unwrap().contains("exists already"));
        // The second of two copies looks like the only one with the same change.
        let turned = "body/chassis/attitude=0.8 0.6 0 0";
        let two = json!({ "file": "quadrotor.xml", "copies": 2, "set": [format!("1:{turned}")] });
        assistant.ask("load_model", two).await;
        assistant.ask("load_model", json!({ "file": "quadrotor.xml", "set": [turned] })).await;
        let picture = async |model: &str, copy: u32| {
            let draw = json!({ "model": model, "copy": copy, "width": 320, "height": 180 });
            assistant.ask("render_image", draw).await.picture.unwrap()
        };
        let [straight, second] = [picture("model-2", 0).await, picture("model-2", 1).await];
        assert!(second != straight && second == picture("model-3", 0).await);

        let camera = json!({ "model": "model-1", "camera": "tail" });
        let refused = assistant.call("render_image", camera).await;
        assert!(refused.data["message"].as_str().unwrap().contains("no camera 'tail'"));
        let empty = json!({ "model": "model-1", "width": 0 });
        assert!(assistant.call("render_image", empty).await.is_error);
    }
    if cfg!(target_os = "macos") {
        // There is no driver in software, as on a computer without a graphics card.
        let software = json!({ "model": "model-1", "software": true });
        assert!(is_missing(&assistant.call("render_image", software).await));
    }
    for (width, height) in [(1920, 1081), (u32::MAX, u32::MAX)] {
        let large = json!({ "model": "model-1", "width": width, "height": height });
        let refused = assistant.call("render_image", large).await;
        assert!(refused.words.contains("at most 2073600 pixels"), "{}", refused.words);
    }
}

/// A sweep that is not at its end in time gives an error, and the model is free again.
#[tokio::test]
async fn an_analysis_ends_after_the_time_of_a_call() {
    let mut limits = Limits::default();
    limits.call_time = Duration::from_millis(300);
    let assistant = Assistant::new(limits).await;
    load_somehow(&assistant, "quadrotor.xml").await;
    let many = json!({
        "model": "model-1", "over": ["speed=0..3:100", "bank=0..1:200"],
        "flight": { "prefer": "power" }, "file": "sweep.csv",
    });
    let stopped = assistant.call("sweep", many).await;
    assert!(stopped.is_error && stopped.words.contains("0.3 s"), "{}", stopped.words);
    assert!(!assistant.folder.path().join("sweep.csv").exists());
    let time = json!({ "model": "model-1", "path": "simulation/time" });
    assert_eq!(assistant.ask("list_values", time).await.data["values"][0]["value"], 0.0);
}

/// From a hover to a flight that begins with it, and to its linear model.
#[tokio::test]
async fn a_model_begins_in_a_steady_flight() {
    let assistant = assistant().await;
    assistant.ask("load_model", json!({ "file": "quadrotor.xml", "copies": 2 })).await;
    let trim = json!({
        "model": "model-1", "flight": { "numbers": ["speed=5"] }, "begin": true,
        "file": "cruise.json",
    });
    let trim = assistant.ask("trim", trim).await;
    assert_eq!(
        (&trim.data["is_steady"], &trim.data["file"]),
        (&json!(true), &json!("cruise.json"))
    );
    let speed = json!({ "model": "model-1", "path": "body/chassis/velocity/x", "copy": 1 });
    let flown = assistant.ask("run", json!({ "model": "model-1", "seconds": 1 })).await;
    assert_eq!(flown.data["run"]["start_s"], 0.0);
    let after = assistant.ask("list_values", speed).await;
    assert!((number(&after.data["values"][0]["value"]) - 5.0).abs() < 1e-6);

    // The file gives the same start, and is refused when something is already there.
    let load = json!({ "file": "quadrotor.xml", "start": "cruise.json" });
    assistant.ask("load_model", load).await;
    let again = assistant.ask("run", json!({ "model": "model-2", "seconds": 1 })).await;
    assert_eq!(again.data["state_at_end"], flown.data["state_at_end"]);
    let refused = json!({ "model": "model-2", "file": "cruise.json" });
    assert!(assistant.call("trim", refused).await.is_error);

    // What is impossible is an answer, and changes nothing.
    let fast = json!({
        "model": "model-2", "flight": { "numbers": ["speed=900"] }, "begin": true,
        "file": "fast.json",
    });
    let fast = assistant.ask("trim", fast).await;
    assert!(fast.data["is_steady"] == false && fast.words.contains("NO such steady flight"));
    assert!(!assistant.folder.path().join("fast.json").exists());
    let on = assistant.ask("run", json!({ "model": "model-2", "steps": 1 })).await;
    assert_eq!(on.data["run"]["start_s"], 1.0);

    let linear = assistant.ask("linearize", json!({ "model": "model-1" })).await;
    let states = linear.data["states"].as_array().unwrap().len();
    assert_eq!(linear.data["a"].as_array().unwrap().len(), states);
    assert_eq!(linear.data["inputs"][0]["unit"], "N");
}

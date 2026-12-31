//! What the guides claim is true for this program.

mod assistant;

use std::path::Path;

use assistant::{Assistant, Said, patient};
use rmcp::model::{ReadResourceRequestParams, ResourceContents};
use rustaerial_mcp::limits::Limits;
use rustaerial_mcp::resources::RESOURCE_BYTES;
use serde_json::{Value, json};

/// The text of a resource, as a client gets it.
async fn text(assistant: &Assistant, uri: &str) -> String {
    let request = ReadResourceRequestParams::new(uri);
    let result = assistant.client.read_resource(request).await.unwrap();
    let [ResourceContents::TextResourceContents { text, uri: own, .. }] = &*result.contents else {
        panic!("{result:?}");
    };
    assert_eq!(own, uri);
    text.clone()
}

async fn guide(assistant: &Assistant, name: &str) -> String {
    text(assistant, &format!("rustaerial://guides/{name}")).await
}

/// The blocks of a language in Markdown.
fn blocks<'t>(guide: &'t str, language: &str) -> Vec<&'t str> {
    let begin = format!("```{language}\n");
    guide.split(&begin).skip(1).map(|rest| rest.split("```").next().unwrap()).collect()
}

/// The rows of the table after this heading, without its first two lines.
fn rows<'t>(guide: &'t str, heading: &str) -> Vec<Vec<&'t str>> {
    let rest = guide.split_once(heading).unwrap().1;
    let table = rest.lines().skip_while(|line| !line.starts_with('|'));
    let rows = table.take_while(|line| line.starts_with('|')).skip(2);
    rows.map(|row| row.trim_matches('|').split(" | ").map(str::trim).collect()).collect()
}

/// A piece of XML in a table. The word `nothing` means that it is missing.
fn code(cell: &str) -> &str {
    if cell == "nothing" { "" } else { cell.trim_matches('`') }
}

fn number(value: &Value) -> f64 {
    value.as_f64().unwrap_or_else(|| panic!("{value}"))
}

#[tokio::test]
async fn all_resources_are_listed_and_short_enough() {
    let assistant = Assistant::new(patient()).await;
    let all = assistant.client.list_all_resources().await.unwrap();
    assert_eq!(all.len(), 5);
    for resource in &all {
        let text = text(&assistant, &resource.uri).await;
        assert!(text.len() <= RESOURCE_BYTES, "{}: {}", resource.uri, text.len());
        assert_eq!(resource.size, Some(text.len() as u64));
        assert!(resource.description.is_some());
    }
    for uri in ["rustaerial://guides/none", "file:///etc/passwd", "../first-model", ""] {
        let request = ReadResourceRequestParams::new(uri);
        let error = assistant.client.read_resource(request).await.unwrap_err().to_string();
        assert!(error.contains("no such resource"), "{error}");
    }
}

#[tokio::test]
async fn the_schema_is_that_of_this_program() {
    let assistant = Assistant::new(patient()).await;
    let schema = text(&assistant, "rustaerial://format/aerial.xsd").await;
    assert_eq!(schema, rustaerial_format::aerial_schema());
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../schema/aerial.xsd");
    let file = std::fs::read_to_string(file).unwrap();
    // Git may give the file other ends of lines on Windows.
    assert_eq!(schema, file.replace("\r\n", "\n"));
}

/// Makes all calls of the guide, as somebody would who follows it.
#[tokio::test]
async fn the_first_model_flies_as_the_guide_says() {
    let assistant = Assistant::new(patient()).await;
    let guide = guide(&assistant, "first-model").await;
    let models = blocks(&guide, "xml");
    let mut answers = Vec::new();
    for call in blocks(&guide, "json") {
        let mut call: Value = serde_json::from_str(call).unwrap();
        if call["arguments"]["text"] == "..." {
            call["arguments"]["text"] = json!(models[0]);
        }
        let tool = call["tool"].as_str().unwrap().to_owned();
        answers.push(assistant.ask(tool.leak(), call["arguments"].take()).await);
    }
    let [_, checked, first, second, flown, height, _, tipped] = &*answers else {
        panic!("{}", answers.len())
    };
    assert_eq!(checked.words, "The file has no errors.");
    assert!(first.words.contains("model-1") && second.words.contains("model-2"));
    let hover = number(&first.data["hover_control"]["value"]);
    assert!((hover - 2.943).abs() < 1e-9, "{hover}");
    assert_eq!(flown.data["run"]["is_complete"], true);
    assert!(flown.words.contains("result-1"));
    let curve = &height.data["curves"][0];
    for name in ["min", "max", "last"] {
        assert!((number(&curve[name]) - 1.0).abs() < 1e-3, "{curve}");
    }
    let state = tipped.data["state_at_end"].as_array().unwrap();
    let attitude = state.iter().find(|own| own["path"] == "body/chassis/attitude").unwrap();
    assert!(number(&attitude["value"][0]) < 0.999, "{attitude}");
}

#[tokio::test]
async fn mistakes_have_the_messages_of_the_guide() {
    let assistant = Assistant::new(patient()).await;
    let first = guide(&assistant, "first-model").await;
    let model = blocks(&first, "xml")[0];
    let guide = guide(&assistant, "common-mistakes").await;
    let broken = |wrong: &str, right: &str| {
        let (wrong, right) = (code(wrong), code(right));
        assert!(model.contains(right), "{right}");
        let mut text = model.replacen(right, wrong, 1);
        if right.contains("CDATA") {
            text = text.replace("]]>", "");
        }
        assistant.write("wrong.xml", &text);
    };
    let said = |said: &Said, message: &str| {
        // The data has `<` as a number, so it is compared as JSON.
        let lists = ["problems", "warnings"].map(|name| said.data[name].as_array());
        let all: Vec<_> = lists.into_iter().flatten().flatten().collect();
        let is_there = all.iter().any(|text| text.as_str().unwrap().contains(message));
        assert!(is_there, "{message}\n{all:?}");
    };
    let found = rows(&guide, "## What check_model finds");
    assert!(found.len() > 5);
    for row in found {
        let [wrong, right, message] = &*row else { panic!("{row:?}") };
        broken(wrong, right);
        said(&assistant.call("check_model", json!({ "file": "wrong.xml" })).await, message);
    }
    let silent = rows(&guide, "## What no message says");
    assert!(silent.len() > 2);
    for row in silent {
        let [wrong, right, _, answer] = &*row else { panic!("{row:?}") };
        broken(wrong, right);
        let checked = assistant.ask("check_model", json!({ "file": "wrong.xml" })).await;
        assert_eq!(checked.words, "The file has no errors.");
        let loaded = assistant.ask("load_model", json!({ "file": "wrong.xml" })).await;
        assert!(loaded.text.contains(code(answer)), "{answer}: {}", loaded.text);
    }
}

#[tokio::test]
async fn units_and_axes_are_as_the_guide_says() {
    let assistant = Assistant::new(patient()).await;
    let first = guide(&assistant, "first-model").await;
    let model = blocks(&first, "xml")[0];
    let model = model.replace("capacity=\"1.5 Ah\"", "capacity=\"1.5\"").replace(
        "</worldbody>",
        "<body name='flap'><joint name='hinge' ref='90'/><geom size='1'/></body></worldbody>",
    );
    assistant.write("units.xml", &model);
    let shown = async |path: &str| {
        let request = json!({ "model": "model-1", "path": path });
        assistant.ask("list_values", request).await.data["values"][0].clone()
    };
    assistant.ask("load_model", json!({ "file": "units.xml" })).await;
    let capacity = shown("battery/pack/capacity").await;
    assert_eq!((number(&capacity["value"]), &capacity["unit"]), (1.5, &json!("C")));
    // In the file it is 90, without a unit.
    let angle = shown("joint/hinge/position").await;
    assert!((number(&angle["value"]) - 90_f64.to_radians()).abs() < 1e-12, "{angle}");
    assert_eq!(angle["unit"], "rad");
    let gravity = shown("simulation/gravity").await;
    assert_eq!(gravity["value"].to_string(), "[0.0,0.0,-9.81]");
    let velocity = shown("body/chassis/velocity").await;
    assert!(velocity["about"].as_str().unwrap().contains("world"), "{velocity}");
    let turning = shown("body/chassis/angular_velocity").await;
    assert!(turning["about"].as_str().unwrap().contains("body"), "{turning}");

    // A rotor at the right side pushes harder: the vehicle leans to the left, which is a
    // negative turn about x, and one at the front lifts the nose.
    for (motors, axis) in [(["m3", "m4"], 1), (["m1", "m4"], 2)] {
        let set: Vec<_> = motors.iter().map(|name| format!("actuator/{name}/control=4")).collect();
        let request = json!({ "file": "units.xml", "set": set, "settle_rotors": true });
        let loaded = assistant.ask("load_model", request).await;
        let name = loaded.words.split_whitespace().last().unwrap().trim_matches('.').to_owned();
        let run = json!({ "model": name, "steps": 20 });
        let state = assistant.ask("run", run).await.data["state_at_end"].take();
        let of = |path: &str| {
            let found = state.as_array().unwrap().iter().find(|own| own["path"] == path);
            found.unwrap()["value"].clone()
        };
        let attitude = of("body/chassis/attitude");
        assert!(number(&attitude[0]) > 0.5, "{attitude}");
        assert!(number(&attitude[axis]) < -1e-4, "{motors:?}: {attitude}");
    }
    // A rotor that turns with the clock turns the body against it, which is positive about z.
    let set = json!(["actuator/m1/control=4", "actuator/m3/control=4"]);
    let request = json!({ "file": "units.xml", "set": set, "settle_rotors": true });
    assistant.ask("load_model", request).await;
    let run = assistant.ask("run", json!({ "model": "model-4", "steps": 20 })).await;
    let state = run.data["state_at_end"].as_array().unwrap();
    let turning = state.iter().find(|own| own["path"] == "body/chassis/angular_velocity").unwrap();
    assert!(number(&turning["value"][2]) > 1e-3, "{turning}");
}

#[tokio::test]
async fn readings_begin_with_zero_as_the_guide_says() {
    let assistant = Assistant::new(patient()).await;
    let path = assistant.folder.path().join("quadrotor.xml");
    let example = std::fs::read_to_string(path).unwrap();
    let late = "<gps_position name='gps' site='imu'/>\
                <sensor_errors sensor='gps' rate='5 Hz' delay='0.2 s'/>";
    assistant.write("late.xml", &example.replace("</aerial>", &format!("{late}</aerial>")));
    assistant.ask("load_model", json!({ "file": "late.xml" })).await;
    let run = json!({ "model": "model-1", "seconds": 1, "rate_hz": 500 });
    assistant.ask("run", run).await;
    let curve = async |path: &str, start: f64| {
        let read = json!({ "result": "result-1", "values": [path], "start_s": start });
        assistant.ask("read_result", read).await.data["curves"][0].clone()
    };
    let gps = curve("sensor/gps/value/z", 0.0).await;
    assert_eq!((&gps["first"], &gps["min"]), (&json!(0.0), &json!(0.0)), "{gps}");
    let baro = curve("sensor/baro/value", 0.0).await;
    assert_eq!((&baro["first"], &baro["min_at_s"]), (&json!(0.0), &json!(0.0)), "{baro}");
    // From the first step on, and after the delay, all of them are measured.
    assert!(number(&curve("sensor/baro/value", 0.002).await["min"]) > 1e5);
    let later = curve("sensor/gps/value/z", 0.25).await;
    assert!((number(&later["first"]) - 1.0).abs() < 0.1, "{later}");

    let limit = "rotor/front_left/motor_current_limit";
    let limit = json!({ "model": "model-1", "path": limit });
    let limit = assistant.ask("list_values", limit).await.data["values"][0].clone();
    assert!(limit["value"].is_null() && limit["path"].is_string(), "{limit}");
}

/// A tool, an argument or a part of an answer that has another name now would mislead.
#[tokio::test]
async fn guides_name_only_what_exists() {
    let assistant = Assistant::new(patient()).await;
    let tools = assistant.client.list_all_tools().await.unwrap();
    let mut known: Vec<String> = Vec::new();
    for tool in &tools {
        known.push(tool.name.to_string());
        let arguments = tool.input_schema["properties"].as_object().unwrap();
        known.extend(arguments.keys().cloned());
    }
    let names = |value: &Value| value.as_object().unwrap().keys().cloned().collect::<Vec<_>>();
    assistant.ask("load_model", json!({ "file": "quadrotor.xml" })).await;
    let run =
        assistant.ask("run", json!({ "model": "model-1", "seconds": 10, "rate_hz": 500 })).await;
    let read = assistant.ask("read_result", json!({ "result": "result-1", "points": 4 })).await;
    let full = json!({ "result": "result-1", "full": true });
    let full = assistant.ask("read_result", full).await;
    assert_eq!(read.data["curves"][0]["is_thinned"], true);
    assert_eq!(run.data["run"]["end"], "completed");
    for part in [
        &run.data,
        &run.data["run"],
        &run.data["curves"],
        &read.data,
        &read.data["curves"][0],
        &full.data,
        &full.data["table_shown"],
    ] {
        known.extend(part.as_object().into_iter().flat_map(|_| names(part)));
    }
    let guide = guide(&assistant, "reading-results").await;
    // The ends of runs are tried by the tests of the tools.
    known.extend(["paused", "failed"].map(str::to_owned));
    // An attribute of the format.
    assert!(rustaerial_format::aerial_schema().contains("name=\"delay\""));
    known.push("delay".into());
    let limits = Limits::default();
    let kept = format!("last {} results and the last {} models", limits.results, limits.models);
    assert!(guide.contains(&kept));
    let load = tools.iter().find(|tool| tool.name == "load_model").unwrap();
    let kept = format!("last {} models", limits.models);
    assert!(load.description.as_ref().unwrap().contains(&kept));
    for word in guide.split('`').skip(1).step_by(2) {
        let is_name = word.bytes().all(|letter| letter.is_ascii_lowercase() || letter == b'_');
        let is_known = known.iter().any(|own| own == word) || ["ct", "cp"].contains(&word);
        assert!(!is_name || is_known, "`{word}` is unknown; known are {known:?}");
    }
    assert!(guide.contains(&format!("{} KiB", rustaerial_mcp::limits::ANSWER_BYTES / 1024)));
}

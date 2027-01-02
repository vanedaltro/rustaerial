//! What is true for every tool: short answers, units, and refusals that help.

mod assistant;

use std::fmt::Write;

use assistant::{Assistant, Said, patient};
use serde_json::{Map, Value, json};

/// A call of each tool that works, one after the other, with every argument that it has.
fn calls(file: &str, value: &str) -> Vec<(&'static str, Value)> {
    let flight = json!({
        "numbers": [], "kind": "flight", "vehicle": null, "speed_of": "air", "prefer": "nearest",
    });
    vec![
        ("list_files", json!({ "folder": ".", "from": 0 })),
        ("check_model", json!({ "file": file, "strict": false })),
        (
            "load_model",
            json!({
                "file": file, "strict": false, "set": [format!("{value}=0.5")], "seed": 1,
                "keyframe": "@0", "settle_rotors": true, "copies": 2, "start": null,
            }),
        ),
        (
            "list_values",
            json!({ "model": "model-1", "search": "", "path": "body", "copy": 1, "from": 1 }),
        ),
        (
            "set_values",
            json!({ "model": "model-1", "set": [format!("{value}=0.25")], "from_start": true }),
        ),
        (
            "run",
            json!({
                "model": "model-1", "steps": 10, "from_start": true, "values": ["body/*/position"],
                "rate_hz": 500,
            }),
        ),
        ("run", json!({ "model": "model-1", "seconds": 0.02 })),
        (
            "read_result",
            json!({
                "result": "result-1", "values": ["body/*/position/z"], "copy": 1, "start_s": 0,
                "end_s": 1, "points": 5, "full": false, "from": 0,
            }),
        ),
        ("read_result", json!({ "result": "result-2", "points": 200 })),
        ("save_result", json!({ "result": "result-1", "file": "a.csv", "overwrite": true })),
        ("read_model_file", json!({ "file": file, "from": 1 })),
        (
            "convert_model",
            json!({ "file": file, "to": "plain", "output": "b.xml", "overwrite": true }),
        ),
        ("convert_model", json!({ "file": "b.xml", "to": "portable", "in_place": true })),
        (
            "trim",
            json!({
                "model": "model-1", "flight": flight, "begin": true, "file": "start.json",
                "overwrite": true,
            }),
        ),
        (
            "linearize",
            json!({
                "model": "model-1", "flight": flight, "around_trim": false, "states": [],
                "inputs": [], "outputs": [], "steps": 1, "file": "linear.npz", "overwrite": true,
            }),
        ),
        ("linearize", json!({ "model": "model-1", "around_trim": false, "sampled_s": 0.1 })),
        (
            "sweep",
            json!({
                "model": "model-1", "over": ["speed=0,1"], "flight": flight, "file": "s.csv",
                "overwrite": true, "from": 1,
            }),
        ),
        ("write_model_file", json!({ "file": "c.xml", "text": "<a/>", "overwrite": true })),
        ("edit_model_file", json!({ "file": "c.xml", "edits": [{ "old": "a", "new": "b" }] })),
    ]
}

/// The example with a keyframe.
fn with_keyframe(assistant: &Assistant) {
    let path = assistant.folder.path().join("quadrotor.xml");
    let example = std::fs::read_to_string(path).unwrap();
    let keyframe = "<keyframe><key name='up' qpos='0 0 2 1 0 0 0'/></keyframe></mujoco>";
    assistant.write("model.xml", &example.replace("</mujoco>", keyframe));
}

async fn assistant() -> Assistant {
    Assistant::new(patient()).await
}

/// Every number has its unit in its name or beside it, or counts something.
fn check_units(name: &str, value: &Value, around: &Map<String, Value>, at: &str) {
    const UNITS: [&str; 9] = ["_s", "_kg", "_m", "_n", "_w", "_pixels", "_bytes", "_hz", "_share"];
    const COUNTS: [&str; 36] = [
        "bodies",
        "joints",
        "actuators",
        "rotors",
        "batteries",
        "sensors",
        "copies",
        "copy",
        "steps",
        "steps_left",
        "rows",
        "count",
        "of",
        "from",
        "next",
        "line",
        "values",
        "contacts_at_end",
        "min",
        "max",
        "mean",
        "first",
        "last",
        "value",
        "points",
        "table",
        "position_m",
        "force_on_second_n",
        "time_s",
        // These have the units of the states, inputs and outputs, or of the axes.
        "a",
        "b",
        "c",
        "d",
        "drift",
        "at",
        "to",
    ];
    // These have the unit of their curve or value, and those of a table are in `columns`.
    const NEEDS_UNIT: [&str; 7] = ["min", "max", "mean", "first", "last", "value", "points"];
    match value {
        Value::Number(_) => {
            let is_known = UNITS.iter().any(|unit| name.ends_with(unit)) || COUNTS.contains(&name);
            assert!(is_known, "{at} has no unit");
            if NEEDS_UNIT.contains(&name) {
                assert!(around["unit"].as_str().is_some_and(|unit| !unit.is_empty()), "{at}");
            }
        }
        Value::Array(items) => {
            for item in items {
                match item {
                    Value::Object(map) => {
                        for (name, value) in map {
                            check_units(name, value, map, &format!("{at}/{name}"));
                        }
                    }
                    _ => check_units(name, item, around, at),
                }
            }
        }
        Value::Object(map) => {
            for (name, value) in map {
                check_units(name, value, map, &format!("{at}/{name}"));
            }
        }
        _ => {}
    }
}

#[tokio::test]
async fn every_number_has_a_unit() {
    let assistant = assistant().await;
    with_keyframe(&assistant);
    let mut calls = calls("model.xml", "actuator/*/control");
    let full = json!({ "result": "result-1", "full": true });
    calls.push(("read_result", full));
    // It falls onto the floor, so there are contacts.
    let down = ["body/chassis/position=0 0 0.019", "body/chassis/velocity=0 0 0"];
    calls.push(("load_model", json!({ "file": "model.xml", "set": down })));
    calls.push(("run", json!({ "model": "model-2", "seconds": 0.1 })));
    let mut last = Value::Null;
    for (tool, arguments) in calls {
        last = assistant.ask(tool, arguments).await.data;
        let map = last.as_object().unwrap();
        check_units("", &last, map, tool);
        if let Some(columns) = last.get("columns").filter(|_| last.get("table").is_some()) {
            let mut columns = columns.as_array().unwrap().iter();
            assert!(columns.all(|column| !column["unit"].as_str().unwrap().is_empty()));
        }
    }
    assert!(last["contacts_at_end"].as_u64() > Some(0) && last["first_touch"].is_array());
}

/// Every argument of every tool refuses what it is not, and the answer names it.
#[tokio::test]
async fn wrong_arguments_are_named() {
    let assistant = assistant().await;
    with_keyframe(&assistant);
    let calls = calls("model.xml", "actuator/*/control");
    let tools = assistant.client.list_all_tools().await.unwrap();
    let picture = json!({
        "model": "model-1", "camera": "@0", "copy": 0, "width": 64, "height": 64,
        "software": false, "file": "a.png", "overwrite": true,
    });
    let mut tried = 0;
    for tool in &tools {
        let name: &'static str = calls
            .iter()
            .map(|call| call.0)
            .find(|name| *name == tool.name)
            .unwrap_or("render_image");
        // All arguments that work, together from all calls of this tool.
        let mut good = Map::new();
        for (_, arguments) in calls.iter().filter(|call| call.0 == name) {
            good.extend(arguments.as_object().unwrap().clone());
        }
        if good.is_empty() {
            good = picture.as_object().unwrap().clone();
        }
        if name == "convert_model" {
            // Only for aircraft of JSBSim. What it does is tested elsewhere.
            good.insert("keyframe".into(), "up".into());
        }
        let properties = tool.input_schema["properties"].as_object().unwrap();
        for argument in properties.keys() {
            assert!(good.contains_key(argument), "{name} has the untested argument {argument}");
            for wrong in [json!({}), json!([[]]), json!(-1.5), json!("\u{0}?")] {
                // A start does not go together with a keyframe, so it is left out above.
                let is_text = good[argument].is_string() || argument == "start";
                let is_number = matches!(
                    &**argument,
                    "start_s" | "end_s" | "seconds" | "rate_hz" | "sampled_s"
                );
                if (is_text && wrong.is_string() && argument != "to")
                    || (is_number && wrong.is_number())
                    // No numbers, which is a hover.
                    || (argument == "flight" && (wrong.is_object() || wrong.is_array()))
                {
                    // These have the right type, and their meaning is tested elsewhere.
                    continue;
                }
                let mut arguments = good.clone();
                arguments.insert(argument.clone(), wrong.clone());
                let refused = assistant.call(name, arguments.into()).await;
                assert!(refused.is_error, "{name} {argument} {wrong}");
                assert_eq!(
                    refused.data["argument"], **argument,
                    "{name} {wrong}: {}",
                    refused.data
                );
                tried += 1;
            }
        }
        // `list_files` needs nothing.
        let required = tool.input_schema.get("required").and_then(Value::as_array);
        for required in required.into_iter().flatten() {
            let mut arguments = good.clone();
            arguments.remove(required.as_str().unwrap());
            let refused = assistant.call(name, arguments.into()).await;
            let message = refused.data["message"].as_str().unwrap();
            assert_eq!(message, format!("missing field `{}`", required.as_str().unwrap()));
        }
    }
    assert!(tried > 100, "{tried}");
}

/// Values of the right type that make no sense.
#[tokio::test]
async fn senseless_requests_say_what_to_do() {
    let assistant = assistant().await;
    with_keyframe(&assistant);
    assistant.ask("load_model", json!({ "file": "model.xml" })).await;
    assistant.ask("run", json!({ "model": "model-1", "seconds": 0.1 })).await;
    let many = vec!["air/wind"; 201];
    let long = "*".repeat(1001);
    let long_change = format!("{long}=1");
    let from_start = |tool: &str, mut arguments: Value| {
        // Whoever wants to begin again has not begun again after a refusal.
        if ["set_values", "run"].contains(&tool) {
            arguments["from_start"] = true.into();
        }
        arguments
    };
    let flight = |flight: Value| json!({ "model": "model-1", "flight": flight });
    for (tool, arguments, expected) in [
        ("list_files", json!({ "folder": "none" }), "none:"),
        ("list_files", json!({ "folder": ".." }), "outside of the folders"),
        ("list_files", json!({ "from": 9999 }), "none left"),
        ("check_model", json!({ "file": "" }), ""),
        ("check_model", json!({ "file": "none.xml" }), "none.xml"),
        ("load_model", json!({ "file": "model.xml", "copies": 0 }), "at least one copy"),
        ("load_model", json!({ "file": "model.xml", "copies": 1025 }), "At most 1024 copies"),
        ("load_model", json!({ "file": "model.xml", "keyframe": "down" }), "the model has up"),
        ("load_model", json!({ "file": "model.xml", "set": ["2:air/wind=1 0 0"] }), "no copy 2"),
        ("load_model", json!({ "file": "model.xml", "set": ["simulation/timestep=-1"] }), "step"),
        ("load_model", json!({ "file": "model.xml", "set": many }), "at most 200 paths"),
        (
            "load_model",
            json!({ "file": "model.xml", "set": [long_change] }),
            "at most 1000 letters",
        ),
        ("list_values", json!({ "model": "model-1", "search": long }), "at most 1000 letters"),
        ("list_values", json!({ "model": "model-1", "path": long }), "at most 1000 letters"),
        (
            "list_values",
            json!({ "model": "model-1", "search": "o ".repeat(21) }),
            "at most 20 words",
        ),
        ("run", json!({ "model": "model-1", "values": [long] }), "at most 1000 letters"),
        ("list_values", json!({ "model": "model-9" }), "no model with this name"),
        ("list_values", json!({ "model": "model-1", "path": "rotor/x" }), "no value 'rotor/x'"),
        ("list_values", json!({ "model": "model-1", "copy": 1 }), "there is no copy 1"),
        ("list_values", json!({ "model": "model-1", "from": 100_000 }), "none left after `from`"),
        ("set_values", json!({ "model": "model-1", "set": [] }), "`set` is empty"),
        ("set_values", json!({ "model": "model-1", "set": ["air/wind"] }), "path=value"),
        ("set_values", json!({ "model": "model-1", "set": ["air/wind=3"] }), "3 numbers"),
        ("set_values", json!({ "model": "model-1", "set": ["air/wind=nan 0 0"] }), "finite"),
        ("set_values", json!({ "model": "model-1", "set": ["*=1"] }), "simulation"),
        ("run", json!({ "model": "model-1", "seconds": -1 }), "zero or more"),
        ("run", json!({ "model": "model-1", "seconds": 1e300 }), "too many steps"),
        ("run", json!({ "model": "model-1", "seconds": 1, "steps": 1 }), "Leave one out"),
        ("run", json!({ "model": "model-1", "steps": u64::MAX }), "too many steps"),
        ("run", json!({ "model": "model-1", "rate_hz": 0 }), "above zero"),
        ("run", json!({ "model": "model-1", "rate_hz": 60 }), "62.5 Hz do"),
        ("run", json!({ "model": "model-1", "values": ["body/chassis/height"] }), "no value"),
        ("run", json!({ "model": "model-1", "values": ["simulation/integrator"] }), "no number"),
        ("read_result", json!({ "result": "model-1" }), "no result with this name"),
        ("read_result", json!({ "result": "result-1", "values": ["air/wind"] }), "no such curve"),
        ("read_result", json!({ "result": "result-1", "start_s": 9 }), "no row"),
        ("read_result", json!({ "result": "result-1", "start_s": 0.1, "end_s": 0 }), "no row"),
        ("read_result", json!({ "result": "result-1", "copy": 7 }), "no row for this copy"),
        ("read_result", json!({ "result": "result-1", "points": 3 }), "from 4 to 200"),
        ("read_result", json!({ "result": "result-1", "from": 9999 }), "none left"),
        ("save_result", json!({ "result": "result-1", "file": "a.txt" }), ".csv or .parquet"),
        ("read_model_file", json!({ "file": "model.xml", "from": 9999 }), "none left"),
        ("convert_model", json!({ "file": "model.xml", "to": "plain" }), "Give either"),
        ("load_model", json!({ "file": "model.xml", "start": "none.json" }), "none.json"),
        ("load_model", json!({ "file": "model.xml", "start": "../a.json" }), "outside"),
        ("trim", flight(json!({ "numbers": ["sped=1"] })), "sped"),
        ("trim", flight(json!({ "numbers": ["speed"] })), "name=number"),
        ("trim", flight(json!({ "numbers": many })), "at most 200"),
        ("trim", flight(json!({ "numbers": [long] })), "at most 1000 letters"),
        ("trim", flight(json!({ "vehicle": long })), "at most 1000 letters"),
        ("trim", flight(json!({ "vehicle": "nobody" })), "nobody"),
        ("trim", json!({ "model": "model-1", "file": "start.txt" }), ".json"),
        ("trim", json!({ "model": "model-1", "file": "../start.json" }), "outside"),
        ("linearize", flight(json!({ "numbers": ["speed=900"] })), "steady"),
        ("linearize", json!({ "model": "model-1", "states": ["roll speed"] }), "roll speed"),
        ("linearize", json!({ "model": "model-1", "steps": 1, "sampled_s": 1 }), "steps"),
        ("linearize", json!({ "model": "model-1", "file": "model.xml" }), ".npz"),
        ("sweep", json!({ "model": "model-1", "over": [] }), ""),
        ("sweep", json!({ "model": "model-1", "over": ["speed=0..1:20001"] }), "at most 20000"),
        ("sweep", json!({ "model": "model-1", "over": ["speed=0,1"], "from": 2 }), "none left"),
    ] {
        for arguments in [arguments.clone(), from_start(tool, arguments)] {
            if arguments["set"] == json!([]) && arguments["from_start"] == true {
                // This only goes back to the start.
                continue;
            }
            let refused: Said = assistant.call(tool, arguments.clone()).await;
            assert!(refused.is_error, "{tool} {arguments}: {}", refused.words);
            let all = format!("{} {}", refused.words, refused.data);
            assert!(all.contains(expected), "{tool} {arguments}: {all}");
        }
    }
    // None of them has changed the model.
    let run = assistant.ask("run", json!({ "model": "model-1", "steps": 1 })).await;
    assert_eq!(run.data["run"]["start_s"], 0.1);
}

/// `Assistant` checks the size of every answer. Here everything is as large as it can be: many
/// bodies with very long names, of letters that need six bytes each.
#[tokio::test]
async fn answers_are_short_for_the_largest_models() {
    let assistant = assistant().await;
    let name = "&lt;\u{202e}".repeat(500);
    let mut bodies = String::new();
    for number in 0..100 {
        let _ = writeln!(
            bodies,
            "<body name='{number}{name}' pos='{number} 0 0'><freejoint/>\
             <geom name='g{number}{name}' size='0.6' mass='1'/></body>"
        );
    }
    let motors = "<motor name='m' joint='j' ctrlrange='0 1'/>";
    assistant.write(
        "large.xml",
        &format!(
            "<mujoco model='{name}'><worldbody><body name='arm'><joint name='j' type='hinge'/>\
             <geom size='0.1' mass='1'/></body>{bodies}</worldbody><actuator>{motors}</actuator>\
             <keyframe><key name='{name}'/></keyframe></mujoco>"
        ),
    );
    let mut calls = calls("large.xml", "actuator/*/control");
    calls.push((
        "read_result",
        json!({ "result": "result-1", "full": true, "values": ["body/0*"] }),
    ));
    calls.push(("render_image", json!({ "model": "model-1", "width": 64, "height": 64 })));
    // It has more states than a linear model can have, and perhaps nothing can draw here.
    let may_be_refused = |tool: &str, answer: &Said| match tool {
        "linearize" => answer.data["message"].as_str().unwrap().contains("at most 600 states"),
        _ => tool == "render_image",
    };
    for (tool, arguments) in calls {
        let answer = assistant.call(tool, arguments).await;
        assert!(
            !answer.is_error || may_be_refused(tool, &answer),
            "{tool}: {} {}",
            answer.words,
            answer.data
        );
        assert_ne!(answer.data["left_out"], "the data is too large to be shown", "{tool}");
    }
    // What refuses can be long too.
    let long = "<".repeat(200_000);
    for (tool, arguments) in [
        ("list_files", json!({ "folder": long })),
        ("check_model", json!({ "file": long })),
        ("load_model", json!({ "file": "large.xml", "set": [long] })),
        ("load_model", json!({ "file": "large.xml", "keyframe": long })),
        ("list_values", json!({ "model": long })),
        ("list_values", json!({ "model": "model-1", "path": long })),
        ("run", json!({ "model": "model-1", "values": [long] })),
        ("read_result", json!({ "result": "result-1", "values": [long] })),
        ("save_result", json!({ "result": "result-1", "file": long })),
        ("read_model_file", json!({ "file": long })),
        ("edit_model_file", json!({ "file": "large.xml", "edits": [{ "old": long, "new": "" }] })),
        ("write_model_file", json!({ "file": long, "text": "" })),
        ("convert_model", json!({ "file": long, "to": "plain", "in_place": true })),
        ("convert_model", json!({ "file": "large.xml", "to": long })),
        ("run", json!({ "model": "model-1", "seconds": long })),
    ] {
        let refused = assistant.call(tool, arguments).await;
        assert!(refused.is_error, "{tool}");
    }
}

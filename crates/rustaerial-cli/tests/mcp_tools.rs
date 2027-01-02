//! What the tools of `rustaerial mcp` say and write is what the command line says and writes,
//! to the last bit.

mod common;

use std::fs;

use common::server::Server;
use common::{EXAMPLE, SAILPLANE, TILT_ROTOR, can_draw, folder, run};
use serde_json::{Value, json};

const CHANGES: [&str; 4] = [
    "actuator/m1/control=2.9",
    "actuator/m2/control=2.97",
    "0:air/wind=1.5 0 0",
    "body/chassis/mass=1.37",
];

#[test]
fn a_run_has_the_state_the_contacts_and_the_files_of_the_command_line() {
    let folder = folder();
    let place = |name: &str| folder.path().join(name);
    let mut server = Server::start(folder.path());
    let changes = [CHANGES[0], CHANGES[1], CHANGES[3], "body/chassis/position=0 0 0.1"];
    for (number, (ending, copies)) in [("csv", 1), ("parquet", 3)].into_iter().enumerate() {
        let recorded = format!("typed.{ending}");
        let copies_text = copies.to_string();
        let mut typed = vec!["run", EXAMPLE, "--json", "--seconds", "1.5", "--seed", "11"];
        typed.extend(["--settle-rotors", "--copies", &copies_text, "--record", &recorded]);
        typed.extend(changes.iter().flat_map(|change| ["--set", change]));
        let typed = run(folder.path(), &typed).json();

        let load = json!({
            "file": EXAMPLE, "set": changes, "seed": 11, "settle_rotors": true, "copies": copies,
        });
        server.good("load_model", &load);
        let model = format!("model-{}", number + 1);
        let flown = server.good("run", &json!({ "model": model, "seconds": 1.5 }));
        let saved = format!("saved.{ending}");
        let result = format!("result-{}", number + 1);
        let rows = server.good("save_result", &json!({ "result": result, "file": saved }));

        assert!(fs::read(place(&recorded)).unwrap() == fs::read(place(&saved)).unwrap());
        assert_eq!(rows["rows"], typed["recording"]["rows"]);
        let shown = flown["state_at_end"].as_array().unwrap();
        let state = typed["final_state"].as_array().unwrap();
        assert_eq!(shown.len(), state.len());
        for (shown, typed) in shown.iter().zip(state) {
            assert_eq!(
                [&shown["path"], &shown["value"], &shown["unit"]],
                [&typed["path"], &typed["data"], &typed["unit"]]
            );
        }
        let contacts = typed["contacts"].as_array().unwrap();
        assert!(!contacts.is_empty(), "it lies on the floor");
        for (shown, typed) in flown["contacts"].as_array().unwrap().iter().zip(contacts) {
            assert_eq!(shown["force_on_second_n"], typed["force"]);
            assert_eq!(shown["position_m"], typed["position"]);
            assert_eq!(shown["distance_m"], typed["distance"]);
            assert_eq!(shown["bodies"], typed["bodies"]);
            assert_eq!(shown["shapes"], typed["shapes"]);
            assert_ne!(shown["bodies"], shown["shapes"]);
        }
        assert_eq!(flown["contacts_at_end"], contacts.len());
        assert_eq!(flown["first_touch"][0], typed["first_touch"]["bodies"]);
        assert_eq!(flown["first_touch"][1], typed["first_touch"]["shapes"]);
        assert_eq!(flown["run"]["steps"], typed["summary"]["steps"]);
        assert_eq!(flown["run"]["end_s"], typed["summary"]["time"]);
    }
}

#[test]
fn copies_fail_at_the_time_of_the_command_line() {
    let folder = folder();
    let ball = "<mujoco><worldbody><body name='ball'><freejoint/><geom size='0.1'/></body>\
                </worldbody></mujoco>";
    fs::write(folder.path().join("ball.xml"), ball).unwrap();
    // This one gets too fast after some time.
    let set = "1:body/ball/velocity/x=1e308";
    let typed = ["run", "ball.xml", "--json", "--seconds", "20", "--copies", "2", "--set", set];
    let typed = run(folder.path(), &typed).json();
    let mut server = Server::start(folder.path());
    server.good("load_model", &json!({ "file": "ball.xml", "copies": 2, "set": [set] }));
    let flown = server.good("run", &json!({ "model": "model-1", "seconds": 20 }));
    let typed = typed["summary"]["failures"].as_array().unwrap();
    let shown = flown["run"]["failures"].as_array().unwrap();
    assert_eq!((typed.len(), shown.len()), (1, 1));
    assert!(typed[0]["time"].as_f64() > Some(0.0), "{typed:?}");
    assert_eq!(
        [&shown[0]["copy"], &shown[0]["time_s"], &shown[0]["not_finite"]],
        [&typed[0]["copy"], &typed[0]["time"], &typed[0]["quantity"]]
    );
}

#[test]
fn values_and_the_hover_control_are_those_of_inspect() {
    let folder = folder();
    let mut server = Server::start(folder.path());
    let typed = ["inspect", EXAMPLE, "--all", "--json", "--set", CHANGES[3]];
    let typed = run(folder.path(), &typed).json();
    let loaded = server.good("load_model", &json!({ "file": EXAMPLE, "set": [CHANGES[3]] }));
    assert_eq!(loaded["hover_control"]["value"], typed["hover_control"]);
    let all = typed["values"].as_array().unwrap();
    let mut from = 0;
    while from < all.len() {
        let shown = server.good("list_values", &json!({ "model": "model-1", "from": from }));
        let shown = shown["values"].as_array().unwrap();
        assert_ne!(shown.len(), 0);
        for shown in shown {
            assert_eq!([&shown["path"], &shown["value"]], [&all[from]["path"], &all[from]["data"]]);
            from += 1;
        }
    }
}

#[test]
fn converted_models_and_pictures_are_the_same_files() {
    let folder = folder();
    let read = |name: &str| fs::read(folder.path().join(name)).unwrap();
    let mut server = Server::start(folder.path());
    run(folder.path(), &["convert", EXAMPLE, "--to", "plain", "--output", "typed.xml"]);
    let convert = json!({ "file": EXAMPLE, "to": "plain", "output": "shown.xml" });
    server.good("convert_model", &convert);
    assert!(read("typed.xml") == read("shown.xml"));
    let to = ["--to", "plain", "--output", "typed-plane.xml", "--keyframe", "launch"];
    run(folder.path(), &[&["convert", SAILPLANE][..], &to].concat());
    let to = json!({ "to": "plain", "output": "shown-plane.xml", "keyframe": "launch" });
    let mut convert = to.clone();
    convert["file"] = SAILPLANE.into();
    server.good("convert_model", &convert);
    assert!(read("typed-plane.xml") == read("shown-plane.xml"));

    if can_draw(folder.path()) {
        let size = ["--size", "320x180", "--output", "typed.png", "--set", CHANGES[0]];
        let typed = [&["render", EXAMPLE, "--seconds", "0.5"][..], &size].concat();
        assert_eq!(run(folder.path(), &typed).code, 0);
        server.good("load_model", &json!({ "file": EXAMPLE, "set": [CHANGES[0]] }));
        server.good("run", &json!({ "model": "model-1", "seconds": 0.5 }));
        let draw = json!({ "model": "model-1", "width": 320, "height": 180, "file": "shown.png" });
        server.good("render_image", &draw);
        assert!(read("typed.png") == read("shown.png"));
    }
}

#[test]
fn refusals_have_the_words_of_the_command_line() {
    let folder = folder();
    let mut server = Server::start(folder.path());
    server.good("load_model", &json!({ "file": EXAMPLE }));
    let load = |set: &str| json!({ "file": EXAMPLE, "set": [set] });
    for (typed, tool, arguments) in [
        (&["--set", "body/chasis/mass=1"][..], "load_model", load("body/chasis/mass=1")),
        (&["--set", "body/chassis/mass=-1"], "load_model", load("body/chassis/mass=-1")),
        (&["--set", "body/chassis/mass"], "load_model", load("body/chassis/mass")),
        (&["--set", "9:air/wind=1 0 0"], "load_model", load("9:air/wind=1 0 0")),
        (&["--keyframe", "up"], "load_model", json!({ "file": EXAMPLE, "keyframe": "up" })),
        (&["--seconds=-1"], "run", json!({ "model": "model-1", "seconds": -1 })),
        (
            &["--record", "a.csv", "--rate", "60"],
            "run",
            json!({ "model": "model-1", "rate_hz": 60 }),
        ),
        (
            &["--record", "a.csv", "--value", "simulation/integrator"],
            "run",
            json!({ "model": "model-1", "values": ["simulation/integrator"] }),
        ),
    ] {
        let error = run(folder.path(), &[&["run", EXAMPLE, "--json"], typed].concat()).json();
        let (is_error, data) = server.call(tool, &arguments);
        assert!(is_error, "{arguments}");
        assert_eq!(data["message"], error["error"]["message"], "{arguments}");
    }
}

/// The Python package has the same numbers too: its `test_analysis.py` compares them.
#[test]
fn steady_flights_and_linear_models_are_the_same() {
    let folder = folder();
    let read = |name: &str| fs::read(folder.path().join(name)).unwrap();
    let mut server = Server::start(folder.path());
    server.good("load_model", &json!({ "file": TILT_ROTOR }));
    let of = |shown: &Value, name: &str| -> Vec<Value> {
        shown.as_array().unwrap().iter().map(|item| item[name].clone()).collect()
    };

    let numbers = ["speed=9", "tilt_servo=0..1.6"];
    let typed = ["--prefer", "power", "--json", "--output", "typed.json"];
    let typed = run(folder.path(), &[&["trim", TILT_ROTOR][..], &numbers, &typed].concat()).json();
    let flight = json!({ "numbers": numbers, "prefer": "power" });
    let trim = json!({ "model": "model-1", "flight": flight, "file": "shown.json" });
    let shown = server.good("trim", &trim);
    assert_eq!(shown["is_steady"], true);
    for list in ["numbers", "flight"] {
        assert_eq!(of(&shown[list], "value"), of(&typed["trim"][list], "value"));
    }
    assert_eq!(shown["power_w"], typed["trim"]["power"]);
    assert!(read("typed.json") == read("shown.json"));

    for ending in ["npz", "mat"] {
        let (one, other) = (format!("typed.{ending}"), format!("shown.{ending}"));
        let typed = ["linearize", TILT_ROTOR, "speed=9", "--sampled", "0.02", "--output", &one];
        let typed = run(folder.path(), &[&typed[..], &["--json"]].concat()).json();
        let linear = json!({
            "model": "model-1", "flight": { "numbers": ["speed=9"] }, "sampled_s": 0.02,
            "file": other,
        });
        let shown = server.good("linearize", &linear);
        for name in ["a", "b", "c", "d"] {
            assert_eq!(shown[name], typed["linear"][name], "{name}");
        }
        assert!(read(&one) == read(&other));
    }

    let over = ["speed=0..16:5", "tilt_servo=0,0.5"];
    let typed = ["sweep", TILT_ROTOR, "--over", over[0], "--over", over[1], "--json"];
    let typed = run(folder.path(), &[&typed[..], &["--output", "typed.csv"]].concat()).json();
    let sweep = json!({ "model": "model-1", "over": over, "file": "shown.csv" });
    let shown = server.good("sweep", &sweep);
    assert_eq!(shown["possible_on_last_axis"], typed["sweep"]["possible"]);
    assert_eq!(of(&shown["points"], "power_w"), of(&typed["sweep"]["points"], "power"));
    assert!(read("typed.csv") == read("shown.csv"));
}

#[test]
fn the_tool_call_of_the_guide_works() {
    let guide = fs::read_to_string(common::repository().join("docs/trim.md")).unwrap();
    let (_, call) = guide.split_once("```json trim\n").unwrap();
    let call = serde_json::from_str(call.split_once("```").unwrap().0).unwrap();
    let folder = folder();
    let mut server = Server::start(folder.path());
    server.good("load_model", &json!({ "file": TILT_ROTOR }));
    assert_eq!(server.good("trim", &call)["is_steady"], true);
    let flown = server.good("run", &json!({ "model": "model-1", "seconds": 0.5 }));
    let state = flown["state_at_end"].as_array().unwrap();
    let velocity = state.iter().find(|value| value["path"] == "body/hull/velocity").unwrap();
    assert!((velocity["value"][0].as_f64().unwrap() - 14.0).abs() < 1e-6, "{velocity}");
}

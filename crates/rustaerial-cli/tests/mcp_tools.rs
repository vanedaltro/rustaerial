//! What the tools of `rustaerial mcp` say and write is what the command line says and writes,
//! to the last bit.

mod common;

use std::fs;

use common::server::Server;
use common::{EXAMPLE, SAILPLANE, can_draw, folder, run};
use serde_json::json;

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

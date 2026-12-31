//! `rustaerial mcp` as a program: how it starts and ends, and what it prints.

mod common;

use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;
use std::path::Path;
use std::process::{Child, Command, Stdio};

use common::server::Server;
use common::{EXAMPLE, finish, folder, program, repository, run};
use serde_json::{Value, json};

#[test]
fn a_model_is_checked_and_loaded_with_the_numbers_of_the_command_line() {
    let folder = folder();
    let typed = run(folder.path(), &["check", EXAMPLE, "--json"]).json()["model"].clone();
    let mut server = Server::start(folder.path());
    let checked = server.good("check_model", &json!({ "file": EXAMPLE }));
    // Both print the shortest number that means the same bits.
    assert_eq!(checked["model"]["mass_kg"], typed["mass"], "{checked} {typed}");
    assert_eq!(checked["model"]["step_s"], typed["timestep"]);
    assert_eq!(checked["model"]["rotors"], typed["rotors"]);
    let load = json!({ "name": "load_model", "arguments": { "file": EXAMPLE } });
    let loaded = server.ask("tools/call", &load);
    assert_eq!(loaded["content"][0]["text"], "The model is loaded as model-1.");
    assert_eq!(server.close(), (0, String::new(), String::new()));
}

#[test]
fn mistakes_have_the_words_of_the_command_line() {
    let folder = folder();
    let wrong = "<mujoco>\n<worldbody><body mas='1'/></worldbody>\n<nothing/>\n</mujoco>";
    fs::write(folder.path().join("wrong.xml"), wrong).unwrap();
    let typed = run(folder.path(), &["check", "wrong.xml", "--json"]).json();
    let mut server = Server::start(folder.path());
    let (is_error, data) = server.call("check_model", &json!({ "file": "wrong.xml" }));
    assert!(is_error);
    let typed = typed["error"]["problems"].as_array().unwrap();
    let texts: Vec<_> = typed.iter().map(|problem| &problem["text"]).collect();
    assert!(texts.len() > 1, "{texts:?}");
    assert_eq!(data["problems"].as_array().unwrap().iter().collect::<Vec<_>>(), texts);
}

#[test]
fn an_include_outside_is_refused_with_its_name() {
    let outside = tempfile::tempdir().unwrap();
    let secret = outside.path().join("secret.xml");
    fs::write(&secret, "<mujoco><worldbody/></mujoco>").unwrap();
    let folder = folder();
    let model = format!("<mujoco><include file='{}'/></mujoco>", secret.display());
    fs::write(folder.path().join("model.xml"), model).unwrap();
    // For a person who types it, this is allowed as before.
    assert_eq!(run(folder.path(), &["check", "model.xml"]).code, 0);
    let mut server = Server::start(folder.path());
    let (is_error, data) = server.call("check_model", &json!({ "file": "model.xml" }));
    assert!(is_error);
    let problem = data["problems"][0].as_str().unwrap();
    assert!(problem.contains("secret.xml") && problem.contains("outside of"), "{problem}");
}

#[test]
fn it_ends_with_its_client_and_keeps_standard_output_clean() {
    let folder = folder();
    let ended = Server::start(folder.path()).close();
    assert_eq!(ended, (0, String::new(), String::new()));
    // Without a word from a client.
    let silent = run(folder.path(), &["mcp", "--folder", "."]);
    assert_eq!((silent.code, &*silent.out), (0, ""), "{silent:?}");
    // What cannot be served is said on standard error only.
    for (arguments, expected) in
        [(&["mcp"][..], "--folder"), (&["mcp", "--folder", "nothing"], "nothing")]
    {
        let refused = run(folder.path(), arguments);
        assert_eq!((refused.code, &*refused.out), (2, ""), "{refused:?}");
        assert!(refused.err.contains(expected), "{refused:?}");
    }
}

/// A run that would take for ever does not keep the program.
#[test]
fn a_client_that_disappears_ends_its_run() {
    let folder = folder();
    let mut server = Server::start(folder.path());
    server.good("load_model", &json!({ "file": EXAMPLE }));
    server.send(&endless_run());
    let (code, _, errors) = server.close();
    assert_eq!((code, &*errors), (0, ""));
}

fn endless_run() -> Value {
    let run = json!({
        "name": "run", "arguments": { "model": "model-1", "seconds": 1e7 },
        "_meta": { "progressToken": "how far" },
    });
    json!({ "jsonrpc": "2.0", "id": "endless", "method": "tools/call", "params": run })
}

#[test]
fn a_run_says_how_far_it_is_until_it_is_cancelled() {
    let folder = folder();
    let mut server = Server::start(folder.path());
    server.good("load_model", &json!({ "file": EXAMPLE }));
    server.send(&endless_run());
    let mut last = 0.0;
    for _ in 0..3 {
        let note = server.receive();
        assert_eq!(note["method"], "notifications/progress", "{note}");
        let note = &note["params"];
        assert_eq!((&note["progressToken"], &note["total"]), (&json!("how far"), &json!(1e7)));
        assert!(note["progress"].as_f64().unwrap() > last, "{note}");
        assert!(note["message"].as_str().unwrap().contains("s are simulated"), "{note}");
        last = note["progress"].as_f64().unwrap();
    }
    let cancel = json!({ "requestId": "endless", "reason": "enough" });
    let method = "notifications/cancelled";
    server.send(&json!({ "jsonrpc": "2.0", "method": method, "params": cancel }));
    // Nobody hears of it any more, and the server goes on. A last note may be on its way.
    let list = json!({ "name": "list_files", "arguments": {} });
    server.send(&json!({ "jsonrpc": "2.0", "id": "next", "method": "tools/call", "params": list }));
    loop {
        let message = server.receive();
        if message["id"] == "next" {
            assert_eq!(message["result"]["isError"], false, "{message}");
            break;
        }
        assert_eq!(message["method"], "notifications/progress", "{message}");
    }
    assert_eq!(server.close().0, 0);
}

/// Stops the program also if the test fails.
struct Killed(Child);

impl Drop for Killed {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// Serves the folder `examples` over HTTP. Returns also the line that it printed, and its
/// address.
fn over_http(folder: &Path) -> (Killed, String, String) {
    let mut command = program(folder);
    command.args(["mcp", "--folder", "examples", "--http", "0", "--token-file", "token"]);
    command.stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped());
    let mut child = Killed(command.spawn().unwrap());
    let mut line = String::new();
    BufReader::new(child.0.stderr.take().unwrap()).read_line(&mut line).unwrap();
    let address = line.split("http://").nth(1).unwrap().split("/mcp").next().unwrap().to_owned();
    (child, line, address)
}

#[test]
fn over_http_it_says_where_it_is_but_not_the_token() {
    let folder = folder();
    let (mut child, line, address) = over_http(folder.path());
    let token = fs::read_to_string(folder.path().join("token")).unwrap();
    assert!(!line.contains(token.trim()), "{line}");
    let status = |token: &str| {
        let mut stream = TcpStream::connect(&address).unwrap();
        let body = r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":
            "2025-06-18","capabilities":{},"clientInfo":{"name":"test","version":"1"}}}"#;
        write!(
            stream,
            "POST /mcp HTTP/1.1\r\nHost: {address}\r\nAuthorization: Bearer {token}\r\n\
             Content-Type: application/json\r\nAccept: application/json, text/event-stream\r\n\
             Connection: close\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        )
        .unwrap();
        let mut answer = String::new();
        stream.read_to_string(&mut answer).unwrap();
        answer.split(' ').nth(1).unwrap().to_owned()
    };
    assert_eq!(status(token.trim()), "200");
    assert_eq!(status("wrong"), "401");
    child.0.kill().unwrap();
    let mut printed = String::new();
    child.0.stdout.take().unwrap().read_to_string(&mut printed).unwrap();
    assert_eq!(printed, "");
}

/// `examples/assistant-tasks/client.py`, with which people try the server from a shell. CI sets
/// `REQUIRE_PYTHON`, so that this is not left out there without being noticed.
#[test]
fn the_client_script_calls_tools_and_reads_resources() {
    let python = ["python3", "python"].into_iter().find(|name| {
        let version = Command::new(name).arg("--version").output();
        version.is_ok_and(|output| output.stdout.starts_with(b"Python 3"))
    });
    let Some(python) = python else {
        assert!(std::env::var_os("REQUIRE_PYTHON").is_none(), "there is no Python");
        eprintln!("skipped: there is no Python");
        return;
    };
    let folder = folder();
    let (_child, _, address) = over_http(folder.path());
    let script = repository().join("examples/assistant-tasks/client.py");
    let url = format!("http://{address}/mcp");
    let ask = |arguments: &[&str]| {
        let mut command = Command::new(python);
        command.current_dir(folder.path()).arg(&script);
        finish(command.args(["--url", &url, "--token-file", "token"]).args(arguments))
    };
    for (arguments, code, expected) in [
        (&["tools"][..], 0, "load_model: Load a model file"),
        (&["tools", "run"], 0, "\"rate_hz\""),
        (&["call", "load_model", r#"{"file": "quadrotor.xml"}"#], 0, "loaded as model-1."),
        // Models stay between calls, although each is on its own.
        (&["call", "run", r#"{"model": "model-1", "steps": 5}"#], 0, "result-1"),
        (&["call", "run", r#"{"model": "model-7"}"#], 1, "no model with this name"),
        (&["call", "fly"], 2, "no such tool"),
        (&["call", "run", "{"], 2, "no JSON"),
        (&["resources"], 0, "rustaerial://guides/first-model"),
        (&["read", "rustaerial://format/aerial.xsd"], 0, "<xs:schema"),
        (&["read", "rustaerial://nothing"], 2, "no such resource"),
    ] {
        let outcome = ask(arguments);
        let said = if code == 2 { &outcome.err } else { &outcome.out };
        assert!(outcome.code == code && said.contains(expected), "{arguments:?}: {outcome:?}");
    }
    fs::write(folder.path().join("token"), "wrong").unwrap();
    let refused = ask(&["tools"]);
    assert!(refused.code == 2 && refused.err.contains("401"), "{refused:?}");
}

#[test]
fn http_needs_a_token_outside_of_the_folders() {
    let folder = folder();
    for (arguments, expected) in [
        (&["mcp", "--folder", ".", "--http", "0"][..], "--token-file"),
        (&["mcp", "--folder", ".", "--token-file", "token"], "--http"),
        (&["mcp", "--folder", ".", "--http", "0", "--token-file", "token"], "must not be in a"),
        (&["mcp", "--folder", ".", "--http", "70000", "--token-file", "token"], "70000"),
    ] {
        let refused = run(folder.path(), arguments);
        assert_eq!((refused.code, &*refused.out), (2, ""), "{refused:?}");
        assert!(refused.err.contains(expected), "{refused:?}");
    }
    assert!(!folder.path().join("token").exists());
}

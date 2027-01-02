//! Clients and model files that want too much, or want what is outside of the folders.

mod assistant;

use std::fs;
use std::time::Duration;

use assistant::{Assistant, patient};
use rmcp::model::{CallToolRequest, CallToolRequestParams, ClientRequest};
use rmcp::service::PeerRequestOptions;
use rustaerial_mcp::Server;
use rustaerial_mcp::folders::Folders;
use rustaerial_mcp::state::State;
use serde_json::{Value, json};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::time::timeout;

const LONG: Duration = Duration::from_secs(120);

fn world(content: &str) -> String {
    format!("<mujoco><worldbody>{content}</worldbody></mujoco>")
}

fn with_asset(asset: &str, shape: &str) -> String {
    world(shape).replace("<worldbody>", &format!("<asset>{asset}</asset><worldbody>"))
}

/// Small files that would need gigabytes are refused before they take them.
#[tokio::test]
async fn no_model_takes_more_memory_than_it_may() {
    let assistant = Assistant::new(patient()).await;
    let body = "<body><freejoint/><geom size='1'/></body>";
    let link = "<body pos='0 0 1'><joint axis='0 1 0'/><geom size='0.4'/>";
    let chains = format!("{}{}", link.repeat(400), "</body>".repeat(400));
    for model in [
        world(&format!("<replicate count='900000'>{body}</replicate>")),
        world(&format!("<replicate count='4'>{chains}</replicate>"))
            .replace("<worldbody>", "<size nconmax='1000000'/><worldbody>"),
        with_asset("<texture name='t' type='2d' builtin='flat' width='16000' height='16000'/>", ""),
        with_asset("<hfield name='h' nrow='5000' ncol='5000' size='1 1 1 1'/>", ""),
        world(&"<site/>".repeat(900_000)),
    ] {
        assistant.write("large.xml", &model);
        let said = assistant.call("check_model", json!({ "file": "large.xml" })).await;
        assert!(said.is_error, "{}", &model[..200.min(model.len())]);
        let problem = said.data["problems"][0].as_str().unwrap();
        assert!(problem.starts_with("large.xml:"), "{problem}");
        assert!(problem.contains("512 MiB of memory"), "{problem}");
    }
    // Copies need memory as well.
    let some = world(&format!("<replicate count='100' offset='3 0 0'>{body}</replicate>"));
    assistant.write("some.xml", &some);
    assistant.ask("load_model", json!({ "file": "some.xml", "copies": 2 })).await;
    let mut limits = patient();
    limits.memory_bytes = 16 << 20;
    let assistant = Assistant::new(limits).await;
    assistant.write("some.xml", &some);
    assistant.ask("load_model", json!({ "file": "some.xml" })).await;
    let said = assistant.call("load_model", json!({ "file": "some.xml", "copies": 1000 })).await;
    let text = format!("{} {}", said.words, said.data);
    assert!(said.is_error && text.contains("1000 copies are too many"), "{text}");
    // All of a usual vehicle still fits.
    assistant.ask("load_model", json!({ "file": "quadrotor.xml", "copies": 100 })).await;
}

/// Whatever the server does at that moment, a cancelled call gives its place back.
#[tokio::test]
async fn calls_can_be_cancelled_at_any_time() {
    let mut limits = patient();
    limits.calls_at_once = 1;
    let assistant = Assistant::new(limits).await;
    let many = "<replicate count='3000' offset='3 0 0'><body><freejoint/><geom size='1' \
                contype='0' conaffinity='0'/></body></replicate>";
    assistant.write("many.xml", &world(many));
    assistant.ask("load_model", json!({ "file": "quadrotor.xml" })).await;
    let calls = [
        ("check_model", json!({ "file": "many.xml" })),
        ("load_model", json!({ "file": "many.xml" })),
        ("run", json!({ "model": "model-1", "seconds": 1e6, "from_start": true })),
        ("list_values", json!({ "model": "model-1" })),
        ("write_model_file", json!({ "file": "new.xml", "text": "<mujoco/>", "overwrite": true })),
        ("save_result", json!({ "result": "result-1", "file": "a.csv", "overwrite": true })),
    ];
    for delay in [0, 1, 3, 10, 30] {
        for (tool, arguments) in &calls {
            let arguments = arguments.as_object().unwrap().clone();
            let request = CallToolRequestParams::new(*tool).with_arguments(arguments);
            let request = ClientRequest::CallToolRequest(CallToolRequest::new(request));
            let options = PeerRequestOptions::no_options();
            let sent = assistant.client.send_cancellable_request(request, options).await.unwrap();
            tokio::time::sleep(Duration::from_millis(delay)).await;
            sent.cancel(None).await.unwrap();
        }
        // There is only one place, so this one needs that all others have ended.
        let check = assistant.ask("check_model", json!({ "file": "quadrotor.xml" }));
        timeout(LONG, check).await.unwrap();
    }
    // Neither a half file nor one with another name is left.
    let names: Vec<_> = fs::read_dir(assistant.folder.path())
        .unwrap()
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .filter(|name| !["quadrotor.xml", "many.xml", "new.xml", "a.csv"].contains(&&**name))
        .collect();
    assert!(names.is_empty(), "{names:?}");
}

/// Wherever such a call is when it is cancelled, the model stays as it was.
#[tokio::test]
async fn searches_and_changes_can_be_cancelled() {
    let mut limits = patient();
    limits.calls_at_once = 1;
    let assistant = Assistant::new(limits).await;
    let many = "<replicate count='2000' offset='3 0 0'><body><freejoint/><geom size='1' \
                contype='0' conaffinity='0'/></body></replicate>";
    assistant.write("many.xml", &world(many));
    assistant.ask("load_model", json!({ "file": "many.xml", "copies": 2 })).await;
    // Many stars in each, so that every comparison takes its time.
    let slow = format!("body/{}/position/z", "*0".repeat(480));
    let changes: Vec<_> = (0..200).map(|n| format!("{}:body/*/position=0 0 {n}", n % 2)).collect();
    for (tool, arguments) in [
        ("list_values", json!({ "model": "model-1", "path": slow, "search": "o ".repeat(20) })),
        ("set_values", json!({ "model": "model-1", "set": changes })),
        ("set_values", json!({ "model": "model-1", "set": changes, "from_start": true })),
        ("run", json!({ "model": "model-1", "values": vec!["body/*/position"; 200] })),
        ("load_model", json!({ "file": "many.xml", "set": changes, "copies": 2 })),
        ("linearize", json!({ "model": "model-1", "around_trim": false })),
        ("sweep", json!({ "model": "model-1", "over": ["height=0..100:20000"] })),
    ] {
        for delay in [0, 30, 300] {
            let arguments = arguments.as_object().unwrap().clone();
            let request = CallToolRequestParams::new(tool).with_arguments(arguments);
            let request = ClientRequest::CallToolRequest(CallToolRequest::new(request));
            let options = PeerRequestOptions::no_options();
            let sent = assistant.client.send_cancellable_request(request, options).await.unwrap();
            tokio::time::sleep(Duration::from_millis(delay)).await;
            sent.cancel(None).await.unwrap();
        }
    }
    // It needs the only place. The model is whole, and where it was.
    let time = json!({ "model": "model-1", "path": "simulation/time" });
    let time = timeout(LONG, assistant.ask("list_values", time)).await.unwrap();
    assert_eq!(time.data["values"][0]["value"], 0.0);
}

/// What a client adds to a model with its changes counts too.
#[tokio::test]
async fn changes_need_memory_and_repeating_them_needs_no_more() {
    let mut limits = patient();
    limits.memory_bytes = 64 << 20;
    let assistant = Assistant::new(limits).await;
    let some = "<replicate count='20' offset='3 0 0'><body><freejoint/><geom size='1' \
                contype='0' conaffinity='0'/></body></replicate>";
    assistant.write("some.xml", &world(some));
    assistant.ask("load_model", json!({ "file": "some.xml", "copies": 1000 })).await;
    let set = async |what: &str| {
        for first in (0..1000).step_by(200) {
            let copies = first..first + 200;
            let changes: Vec<_> = copies.map(|copy| format!("{copy}:body/*/{what}")).collect();
            let arguments = json!({ "model": "model-1", "set": changes });
            let said = assistant.call("set_values", arguments).await;
            if said.is_error {
                return said.data["message"].as_str().unwrap().to_owned();
            }
        }
        String::new()
    };
    // Together they would need more than there is.
    for height in 0..10 {
        assert_eq!(set(&format!("position=0 0 {height}")).await, "");
    }
    let mut refusal = String::new();
    for what in ["position", "velocity", "angular_velocity"] {
        for axis in ["x", "y", "z"] {
            refusal.push_str(&set(&format!("{what}/{axis}=1")).await);
        }
    }
    assert!(refusal.contains("64 MiB of memory"), "{refusal}");
}

/// Everything in a model that names a file, with every way to one outside.
#[tokio::test]
async fn a_model_never_shows_a_file_outside() {
    const SECRET: &str = "TOPSECRET 1 2 3";
    let outside = tempfile::tempdir().unwrap();
    let secret = outside.path().join("secret.xml");
    fs::write(&secret, SECRET).unwrap();
    let assistant = Assistant::new(patient()).await;
    fs::create_dir(assistant.folder.path().join("inside")).unwrap();
    let ways = vec![
        secret.display().to_string(),
        format!("inside/../../{}/secret.xml", outside.path().file_name().unwrap().display()),
    ];
    #[cfg(unix)]
    let ways = {
        let link = |target: &std::path::Path, name: &str| {
            std::os::unix::fs::symlink(target, assistant.folder.path().join(name)).unwrap();
        };
        link(&secret, "link.xml");
        link(outside.path(), "folder");
        let up = format!("{}{}", "../".repeat(20), secret.display());
        [ways, vec![up, "link.xml".into(), "folder/secret.xml".into()]].concat()
    };
    let rotor = |table: &str| {
        format!(
            "<mujoco><worldbody><body name='b'><site name='s'/><geom size='1'/></body></worldbody>\
             <aerial version='1'><rotor site='s' spin='cw' diameter='1' cp='0.1'>\
             <table name='C_THRUST' file='{table}'/></rotor></aerial></mujoco>"
        )
    };
    for way in &ways {
        for model in [
            format!("<mujoco><include file='{way}'/></mujoco>"),
            with_asset(&format!("<mesh name='m' file='{way}' content_type='model/obj'/>"), ""),
            with_asset(&format!("<texture name='t' type='2d' file='{way}'/>"), ""),
            with_asset(&format!("<hfield name='h' file='{way}' size='1 1 1 1'/>"), ""),
            with_asset(
                &format!("<model name='m' file='{way}'/>"),
                "<attach model='m' body='b' prefix='p'/>",
            ),
            format!(
                "<mujoco><custom><text name='rustaerial' data='file:{way}'/></custom></mujoco>"
            ),
            rotor(way),
        ] {
            assistant.write("model.xml", &model);
            for tool in ["check_model", "load_model"] {
                let said = assistant.call(tool, json!({ "file": "model.xml" })).await;
                let text = format!("{} {}", said.words, said.data);
                assert!(said.is_error, "{model}");
                assert!(!text.contains("TOPSECRET"), "{model}\n{text}");
                assert!(text.contains("the folders that this server may use"), "{model}\n{text}");
            }
        }
        for (tool, arguments) in [
            ("check_model", json!({ "file": way })),
            ("read_model_file", json!({ "file": way })),
            ("write_model_file", json!({ "file": way, "text": "<mujoco/>", "overwrite": true })),
            (
                "convert_model",
                json!({ "file": "quadrotor.xml", "to": "plain", "output": way, "overwrite": true }),
            ),
        ] {
            let said = assistant.call(tool, arguments).await;
            // Writing replaces a link that is inside, and never follows it.
            let replaces = way == "link.xml" && !["check_model", "read_model_file"].contains(&tool);
            assert!(said.is_error || replaces, "{tool} {way}");
            assert!(!format!("{} {}", said.words, said.data).contains("TOPSECRET"));
            assert_eq!(fs::read_to_string(&secret).unwrap(), SECRET);
        }
    }
}

/// A server that reads lines from a client that does not know the protocol.
#[tokio::test]
async fn rubbish_and_long_lines_do_not_end_the_server() {
    let folder = tempfile::tempdir().unwrap();
    let mut limits = patient();
    limits.message_bytes = 10_000;
    let state = State::new(Folders::open(&[folder.path().to_owned()]).unwrap(), limits.clone());
    let (ours, theirs) = tokio::io::duplex(1 << 16);
    let (input, output) = tokio::io::split(theirs);
    let transport = rmcp::transport::async_rw::AsyncRwTransport::new(input, output)
        .with_max_line_length(limits.message_bytes);
    tokio::spawn(async move {
        let running = rmcp::ServiceExt::serve(Server::new(state), transport).await.unwrap();
        running.waiting().await
    });
    let (read, mut write) = tokio::io::split(ours);
    let mut lines = BufReader::new(read).lines();
    let hello = json!({ "jsonrpc": "2.0", "id": "hello", "method": "initialize", "params": {
        "protocolVersion": "2025-06-18",
        "capabilities": {},
        "clientInfo": { "name": "test", "version": "1" }
    } });
    let mut send = async |bytes: &[u8]| {
        write.write_all(bytes).await.unwrap();
        write.write_all(b"\n").await.unwrap();
    };
    let mut answer = async |id: &str| {
        timeout(LONG, async {
            loop {
                let line = lines.next_line().await.unwrap().unwrap();
                let message: Value = serde_json::from_str(&line).unwrap();
                if message["id"] == id {
                    return message;
                }
            }
        })
        .await
        .unwrap()
    };
    send(hello.to_string().as_bytes()).await;
    assert_eq!(answer("hello").await["result"]["serverInfo"]["name"], "rustaerial");
    send(br#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#).await;
    let (deep, long) = ("[".repeat(9000), "x".repeat(100_000));
    for (number, rubbish) in [
        &b"nothing"[..],
        b"",
        b"{}",
        b"\xff\xfe\x00",
        b"[1, 2]",
        br#"{"jsonrpc":"2.0","id":{},"method":"tools/list"}"#,
        br#"{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":5}}"#,
        br#"{"jsonrpc":"2.0","method":"notifications/cancelled","params":{"requestId":99}}"#,
        deep.as_bytes(),
        long.as_bytes(),
    ]
    .into_iter()
    .enumerate()
    {
        send(rubbish).await;
        let id = format!("after-{number}");
        let ask = json!({ "jsonrpc": "2.0", "id": id, "method": "tools/list" });
        send(ask.to_string().as_bytes()).await;
        assert!(answer(&id).await["result"]["tools"].is_array());
    }
    // A request that is too long gets an answer, so that nobody waits for it.
    let long = json!({ "jsonrpc": "2.0", "id": "long", "method": "tools/call", "params": {
        "name": "check_model", "arguments": { "file": "x".repeat(50_000) }
    } });
    send(long.to_string().as_bytes()).await;
    assert!(answer("long").await["error"].is_object());
}

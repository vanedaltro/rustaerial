//! The server over HTTP, asked with plain text over a socket, as anybody on the computer can.

use std::fs;
use std::io::{ErrorKind, Read, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpStream, UdpSocket};
use std::path::PathBuf;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rustaerial_mcp::limits::Limits;
use rustaerial_mcp::{HttpOptions, HttpServer, McpError, Options};
use serde_json::{Value, json};
use tempfile::TempDir;
use tokio::sync::oneshot;

/// Longer than anything here should take.
const LONG: Duration = Duration::from_secs(120);
const MODEL: &str = "<mujoco><worldbody><site/></worldbody></mujoco>";

struct Running {
    port: u16,
    token: String,
    place: TempDir,
    end: Option<oneshot::Sender<()>>,
    thread: Option<JoinHandle<Result<(), McpError>>>,
}

/// What came back.
#[derive(Debug)]
struct Reply {
    status: u16,
    head: String,
    body: String,
}

fn options(place: &TempDir, limits: Limits) -> (Options, HttpOptions) {
    let folder = place.path().join("models");
    fs::create_dir_all(&folder).unwrap();
    let token_file = place.path().join("token");
    (Options { folders: vec![folder], limits }, HttpOptions { port: 0, token_file })
}

impl Running {
    fn new(limits: Limits) -> Self {
        let place = tempfile::tempdir().unwrap();
        let (options, http) = options(&place, limits);
        let server = HttpServer::new(&options, &http).unwrap();
        let port = server.url().strip_suffix("/mcp").unwrap().rsplit(':').next().unwrap().parse();
        let token = fs::read_to_string(&http.token_file).unwrap().trim().to_owned();
        let (end, ended) = oneshot::channel();
        let thread = thread::spawn(move || {
            server.run(async {
                let _ = ended.await;
            })
        });
        Self { port: port.unwrap(), token, place, end: Some(end), thread: Some(thread) }
    }

    fn connect(&self) -> TcpStream {
        let begin = Instant::now();
        let stream = loop {
            match TcpStream::connect((Ipv4Addr::LOCALHOST, self.port)) {
                // The other end of a connection needs a port too, and other programs on this
                // computer can have used up all of them for a moment.
                Err(error) if error.kind() == ErrorKind::AddrNotAvailable => {
                    assert!(begin.elapsed() < LONG, "{error}");
                    thread::sleep(Duration::from_millis(100));
                }
                result => break result.unwrap(),
            }
        };
        stream.set_read_timeout(Some(LONG)).unwrap();
        stream
    }

    fn send(&self, request: &[u8]) -> Reply {
        let mut stream = self.connect();
        // The server may answer and close before it has read everything.
        let _ = stream.write_all(request);
        let mut text = Vec::new();
        let _ = stream.read_to_end(&mut text);
        let text = String::from_utf8_lossy(&text).into_owned();
        let (head, body) = text.split_once("\r\n\r\n").unwrap_or((&text, ""));
        let status = head.split(' ').nth(1).and_then(|status| status.parse().ok()).unwrap_or(0);
        Reply { status, head: head.to_ascii_lowercase(), body: body.into() }
    }

    /// The usual lines before a request, each of which can be another.
    fn head(&self) -> Vec<(&'static str, String)> {
        vec![
            ("Host", format!("127.0.0.1:{}", self.port)),
            ("Authorization", format!("Bearer {}", self.token)),
            ("Content-Type", "application/json".into()),
            ("Accept", "application/json, text/event-stream".into()),
            ("Connection", "close".into()),
        ]
    }

    fn post(&self, head: &[(&str, String)], body: &str) -> Reply {
        self.send(request("POST /mcp", head, body).as_bytes())
    }

    /// Says hello, and returns the lines for all later requests of this client.
    fn hello(&self) -> Vec<(&'static str, String)> {
        let mut head = self.head();
        let reply = self.post(&head, &hello());
        assert_eq!(reply.status, 200, "{reply:?}");
        let line = reply.head.lines().find_map(|line| line.strip_prefix("mcp-session-id: "));
        head.push(("Mcp-Session-Id", line.unwrap().to_owned()));
        let done = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
        assert_eq!(self.post(&head, &done.to_string()).status, 202);
        head
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        drop(self.end.take());
        let result = self.thread.take().unwrap().join();
        if !thread::panicking() {
            result.unwrap().unwrap();
        }
    }
}

fn request(what: &str, head: &[(&str, String)], body: &str) -> String {
    format!("{what} HTTP/1.1\r\n{}Content-Length: {}\r\n\r\n{body}", lines(head), body.len())
}

fn lines(head: &[(&str, String)]) -> String {
    let lines: Vec<_> = head.iter().map(|(name, value)| format!("{name}: {value}\r\n")).collect();
    lines.concat()
}

fn hello() -> String {
    ask(
        "initialize",
        &json!({
            "protocolVersion": "2025-06-18",
            "capabilities": {},
            "clientInfo": { "name": "test", "version": "1" }
        }),
    )
}

fn ask(method: &str, parameters: &Value) -> String {
    json!({ "jsonrpc": "2.0", "id": 1, "method": method, "params": parameters }).to_string()
}

/// The answer in a stream of events.
fn message(reply: &Reply) -> Value {
    let lines = reply.body.lines().filter_map(|line| line.strip_prefix("data: "));
    let mut messages = lines.filter_map(|line| serde_json::from_str::<Value>(line).ok());
    messages.next_back().unwrap_or_else(|| panic!("{reply:?}"))
}

#[test]
fn a_client_with_the_token_uses_the_tools() {
    let server = Running::new(Limits::default());
    fs::write(server.place.path().join("models/m.xml"), MODEL).unwrap();
    let head = server.hello();
    let call = json!({ "name": "check_model", "arguments": { "file": "m.xml" } });
    let answer = message(&server.post(&head, &ask("tools/call", &call)));
    assert_eq!(answer["result"]["content"][0]["text"], "The file has no errors.", "{answer}");
    // The name `localhost` means the same, in any letters.
    let mut other = head.clone();
    other[0].1 = format!("LocalHost:{}", server.port);
    assert_eq!(server.post(&other, &ask("tools/list", &json!({}))).status, 200);
}

#[test]
fn everybody_else_is_refused_before_anything_is_read() {
    let server = Running::new(Limits::default());
    let port = server.port;
    let without = |name: &str| {
        let mut head = server.head();
        head.retain(|(own, _)| *own != name);
        head
    };
    let with = |name: &'static str, value: &str| {
        let mut head = without(name);
        head.push((name, value.to_owned()));
        head
    };
    let twice = |name: &'static str, value: &str| {
        let mut head = server.head();
        head.push((name, value.to_owned()));
        head
    };
    let token = &server.token;
    let mut wrong = token.clone();
    wrong.replace_range(63.., if token.ends_with('0') { "1" } else { "0" });
    let refused = [
        (401, without("Authorization")),
        (401, with("Authorization", "")),
        (401, with("Authorization", "Bearer")),
        (401, with("Authorization", "Bearer ")),
        (401, with("Authorization", token)),
        (401, with("Authorization", &format!("Basic {token}"))),
        (401, with("Authorization", &format!("Bearer {wrong}"))),
        (401, with("Authorization", &format!("Bearer {}", &token[..63]))),
        (401, with("Authorization", &format!("Bearer {token}0"))),
        (401, twice("Authorization", &format!("Bearer {token}"))),
        (403, without("Host")),
        (403, with("Host", "example.com")),
        (403, with("Host", &format!("example.com:{port}"))),
        (403, with("Host", "127.0.0.1")),
        (403, with("Host", "localhost:1")),
        (403, with("Host", &format!("127.0.0.1.example.com:{port}"))),
        (403, with("Host", &format!("example.com@127.0.0.1:{port}"))),
        (403, twice("Host", "example.com")),
        (403, with("Origin", "http://example.com")),
        (403, with("Origin", "null")),
        (403, with("Origin", &format!("http://127.0.0.1:{port}"))),
        (403, with("Origin", "")),
    ];
    for (status, head) in refused {
        let reply = server.post(&head, &hello());
        // hyper refuses some of them by itself.
        assert!([status, 400].contains(&reply.status), "{head:?}: {reply:?}");
        assert!(!reply.head.contains("mcp-session-id"), "{reply:?}");
        assert!(!reply.head.contains("access-control"), "{reply:?}");
        assert!(!reply.body.contains(token.as_str()), "{reply:?}");
    }
    let reply = server.post(&without("Authorization"), "");
    assert!(reply.head.contains("www-authenticate: bearer"), "{reply:?}");
    assert!(reply.body.contains("--token-file"), "{reply:?}");
    // Also for other methods, such as the question of a browser whether it may ask.
    for method in ["OPTIONS /mcp", "GET /mcp", "DELETE /mcp", "GET /", "PUT /x"] {
        let reply = server.send(request(method, &without("Authorization"), "").as_bytes());
        assert_eq!(reply.status, 401, "{method}");
    }
    let absolute = request("POST http://example.com/mcp", &server.head(), &hello());
    assert_eq!(server.send(absolute.as_bytes()).status, 403);
    assert_eq!(server.send(request("POST /other", &server.head(), "").as_bytes()).status, 404);
}

#[test]
fn only_this_computer_can_connect() {
    let server = Running::new(Limits::default());
    // The address that this computer has for others. Nothing is sent to find it.
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).unwrap();
    let Ok(()) = socket.connect((Ipv4Addr::new(192, 0, 2, 1), 9)) else { return };
    let IpAddr::V4(own) = socket.local_addr().unwrap().ip() else { return };
    if own.is_loopback() || own.is_unspecified() {
        return;
    }
    let address = SocketAddr::from((own, server.port));
    let reached = TcpStream::connect_timeout(&address, Duration::from_secs(5));
    assert!(reached.is_err(), "{address} answers");
}

#[test]
fn rubbish_and_huge_requests_do_no_harm() {
    let mut limits = Limits::default();
    limits.message_bytes = 10_000;
    let server = Running::new(limits);
    for rubbish in [&b"\x16\x03\x01\x00\xff\x00"[..], b"\r\n\r\n", b"GET\r\n\r\n", &[0xff; 5000]] {
        let mut stream = server.connect();
        let _ = stream.write_all(rubbish);
        // Some of it could be the beginning of a request.
        let _ = stream.shutdown(std::net::Shutdown::Write);
        let mut text = Vec::new();
        let _ = stream.read_to_end(&mut text);
        assert!(!String::from_utf8_lossy(&text).contains(" 200 "));
    }
    let mut head = server.head();
    head.push(("X-Long", "a".repeat(100_000)));
    assert_ne!(server.post(&head, &hello()).status, 200);
    for (body, status) in [
        ("", 400),
        ("{", 400),
        ("[]", 400),
        (r#"{"jsonrpc":"2.0","id":1,"method":"nothing"}"#, 400),
        (&*"[".repeat(9000), 400),
        (&*" ".repeat(10_001), 413),
    ] {
        let reply = server.post(&server.head(), body);
        assert_eq!(reply.status, status, "{reply:?}");
    }
    // Many parts without a length, as long as the server wants them.
    let head = lines(&server.head());
    let part = format!("1000\r\n{}\r\n", " ".repeat(0x1000));
    let endless = format!(
        "POST /mcp HTTP/1.1\r\n{head}Transfer-Encoding: chunked\r\n\r\n{}",
        part.repeat(100)
    );
    assert_ne!(server.send(endless.as_bytes()).status, 200);
    // It still works.
    server.hello();
}

#[test]
fn the_number_of_clients_and_connections_is_limited() {
    let mut limits = Limits::default();
    (limits.clients, limits.connections) = (2, 3);
    let server = Running::new(limits);
    let first = server.hello();
    server.hello();
    let third = server.post(&server.head(), &hello());
    assert_eq!(third.status, 503, "{third:?}");
    assert_eq!(server.post(&first, &ask("tools/list", &json!({}))).status, 200);
    // One that says goodbye makes room.
    let bye = server.send(request("DELETE /mcp", &first, "").as_bytes());
    assert!(bye.status < 300, "{bye:?}");
    server.hello();
    // Those that say nothing keep others waiting only until they are sent away.
    let silent: Vec<_> = (0..3).map(|_| server.connect()).collect();
    // The answer comes, and is the one for a third client.
    assert_eq!(server.post(&server.head(), &hello()).status, 503);
    drop(silent);
}

/// Clients that send request after request and never read an answer keep no place.
#[test]
fn clients_that_never_read_do_not_keep_others_out() {
    let mut limits = Limits::default();
    limits.connections = 3;
    let server = Running::new(limits);
    let without = "GET / HTTP/1.1\r\nHost: x\r\n\r\n".to_owned();
    // With the token, the answers are long and the connection goes on.
    let mut head = server.head();
    head.retain(|(name, _)| *name != "Connection");
    head.push(("MCP-Protocol-Version", "2026-07-28".into()));
    head.push(("Mcp-Method", "tools/list".into()));
    let about = json!({
        "io.modelcontextprotocol/protocolVersion": "2026-07-28",
        "io.modelcontextprotocol/clientCapabilities": {},
    });
    let list = ask("tools/list", &json!({ "_meta": about }));
    let with = request("POST /mcp", &head, &list);
    for requests in [without, with] {
        let greedy: Vec<_> = (0..3)
            .map(|_| {
                let mut stream = server.connect();
                stream.set_write_timeout(Some(Duration::from_secs(1))).unwrap();
                let many = requests.repeat(100);
                // Until the server takes no more, or has closed the connection.
                for _ in 0..1000 {
                    if stream.write_all(many.as_bytes()).is_err() {
                        break;
                    }
                }
                stream
            })
            .collect();
        assert_eq!(server.post(&server.head(), "").status, 400);
        drop(greedy);
    }
}

/// Whoever is refused does not get a second try on the same connection.
#[test]
fn a_refusal_ends_the_connection() {
    let server = Running::new(Limits::default());
    let mut stream = server.connect();
    // It does not wait for the content either, which never comes.
    let head = format!("Host: 127.0.0.1:{}\r\nContent-Length: 1000\r\n\r\n", server.port);
    stream.write_all(format!("POST /mcp HTTP/1.1\r\n{head}").as_bytes()).unwrap();
    let mut answer = String::new();
    stream.read_to_string(&mut answer).unwrap();
    assert!(answer.starts_with("HTTP/1.1 401 "), "{answer}");
    assert!(answer.to_ascii_lowercase().contains("connection: close"), "{answer}");
}

/// Each message comes over a connection of its own, also the one that cancels.
#[test]
fn a_run_can_be_cancelled_or_left() {
    let mut limits = Limits::default();
    (limits.calls_at_once, limits.call_time) = (1, LONG * 10);
    let server = Running::new(limits);
    let example = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/quadrotor.xml");
    fs::copy(example, server.place.path().join("models/m.xml")).unwrap();
    let load = json!({ "name": "load_model", "arguments": { "file": "m.xml" } });
    let run = json!({ "name": "run", "arguments": { "model": "model-1", "seconds": 1e8 } });
    let run = json!({ "jsonrpc": "2.0", "id": 77, "method": "tools/call", "params": run });
    let head = server.hello();
    assert!(message(&server.post(&head, &ask("tools/call", &load)))["result"].is_object());
    let start = || {
        let mut stream = server.connect();
        stream.write_all(request("POST /mcp", &head, &run.to_string()).as_bytes()).unwrap();
        // The beginning of the answer comes when the call is accepted.
        assert!(stream.read(&mut [0; 16]).unwrap() > 0);
        stream
    };
    let stream = start();
    let cancel = json!({
        "jsonrpc": "2.0", "method": "notifications/cancelled", "params": { "requestId": 77 }
    });
    assert_eq!(server.post(&head, &cancel.to_string()).status, 202);
    // There is one place, so this waits until the run has ended.
    assert!(message(&server.post(&head, &ask("tools/call", &load)))["result"].is_object());
    drop(stream);
    // A client that says goodbye ends its calls too.
    let _stream = start();
    assert!(server.send(request("DELETE /mcp", &head, "").as_bytes()).status < 300);
    let head = server.hello();
    assert!(message(&server.post(&head, &ask("tools/call", &load)))["result"].is_object());
}

/// Clients of the newest protocol say who they are in each request, and are not remembered.
#[test]
fn a_client_without_a_session_uses_the_tools_and_can_leave() {
    let mut limits = Limits::default();
    (limits.calls_at_once, limits.call_time) = (1, LONG * 10);
    let server = Running::new(limits);
    fs::write(server.place.path().join("models/m.xml"), MODEL).unwrap();
    let request = |tool: &str, arguments: Value| {
        let mut head = server.head();
        head.push(("MCP-Protocol-Version", "2026-07-28".into()));
        head.push(("Mcp-Method", "tools/call".into()));
        head.push(("Mcp-Name", tool.into()));
        let about = json!({
            "io.modelcontextprotocol/protocolVersion": "2026-07-28",
            "io.modelcontextprotocol/clientCapabilities": {},
        });
        let call = json!({ "name": tool, "arguments": arguments, "_meta": about });
        request("POST /mcp", &head, &ask("tools/call", &call))
    };
    let load = request("load_model", json!({ "file": "m.xml" }));
    let reply = server.send(load.as_bytes());
    assert!(!reply.head.contains("mcp-session-id"), "{reply:?}");
    let loaded = message(&reply);
    assert_eq!(loaded["result"]["content"][0]["text"], "The model is loaded as model-1.");
    // Its run ends when it goes away. There is one place, so the next call waits for that.
    let mut stream = server.connect();
    let run = request("run", json!({ "model": "model-1", "steps": 9_000_000_000_000_u64 }));
    stream.write_all(run.as_bytes()).unwrap();
    assert!(stream.read(&mut [0; 16]).unwrap() > 0);
    drop(stream);
    assert!(message(&server.send(load.as_bytes()))["result"].is_object());
}

fn refused(options: &Options, http: &HttpOptions) -> String {
    match HttpServer::new(options, http) {
        Ok(_) => panic!("it must be refused"),
        Err(error) => error.to_string(),
    }
}

#[test]
fn the_token_is_random_and_stays_in_its_file() {
    let place = tempfile::tempdir().unwrap();
    let (options, mut http) = options(&place, Limits::default());
    drop(HttpServer::new(&options, &http).unwrap());
    let first = fs::read_to_string(&http.token_file).unwrap();
    assert_eq!(first.trim().len(), 64);
    // It is kept for the next start.
    drop(HttpServer::new(&options, &http).unwrap());
    assert_eq!(fs::read_to_string(&http.token_file).unwrap(), first);
    let mut other = http.clone();
    other.token_file = place.path().join("other");
    drop(HttpServer::new(&options, &other).unwrap());
    assert_ne!(fs::read_to_string(&other.token_file).unwrap(), first);

    #[cfg(unix)]
    {
        use std::os::unix::fs::{PermissionsExt, symlink};
        let mode = |path: &PathBuf| fs::metadata(path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode(&http.token_file), 0o600);
        fs::set_permissions(&http.token_file, fs::Permissions::from_mode(0o644)).unwrap();
        assert!(refused(&options, &http).contains("chmod 600"));
        // A link to a file that assistants can read.
        fs::write(place.path().join("models/token"), "a".repeat(40)).unwrap();
        http.token_file = place.path().join("link");
        symlink("models/token", &http.token_file).unwrap();
        assert!(refused(&options, &http).contains("must not be in a folder"));
    }
    let short = place.path().join("short");
    fs::write(&short, "secret").unwrap();
    #[cfg(unix)]
    fs::set_permissions(&short, std::os::unix::fs::PermissionsExt::from_mode(0o600)).unwrap();
    http.token_file = short;
    let error = refused(&options, &http);
    assert!(error.contains("32 to 1024") && !error.contains("secret"), "{error}");
    http.token_file = place.path().join("models/new");
    assert!(refused(&options, &http).contains("must not be in a folder"));
    assert!(!http.token_file.exists());
}

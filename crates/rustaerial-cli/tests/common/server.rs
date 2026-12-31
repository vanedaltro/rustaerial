//! `rustaerial mcp` as an assistant program starts it: a child process that gets and gives one
//! JSON message in each line.

use std::io::{BufRead, BufReader, Read, Write};
use std::path::Path;
use std::process::{Child, ChildStdin, ChildStdout, Stdio};

use serde_json::{Value, json};

use super::program;

/// The server, and its only client.
pub struct Server {
    child: Child,
    /// None after it was closed.
    input: Option<ChildStdin>,
    output: BufReader<ChildStdout>,
    last: u64,
}

impl Server {
    pub fn start(folder: &Path) -> Self {
        let mut command = program(folder);
        command.args(["mcp", "--folder", "."]).stdin(Stdio::piped()).stdout(Stdio::piped());
        let mut child = command.stderr(Stdio::piped()).spawn().unwrap();
        let input = child.stdin.take();
        let output = BufReader::new(child.stdout.take().unwrap());
        let mut server = Self { child, input, output, last: 0 };
        let hello = server.ask(
            "initialize",
            &json!({
                "protocolVersion": "2025-06-18",
                "capabilities": {},
                "clientInfo": { "name": "test", "version": "1" }
            }),
        );
        assert_eq!(hello["serverInfo"]["name"], "rustaerial", "{hello}");
        server.send(&json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }));
        server
    }

    pub fn send(&mut self, message: &Value) {
        writeln!(self.input.as_mut().unwrap(), "{message}").unwrap();
    }

    /// Every line of standard output must be a message.
    pub fn receive(&mut self) -> Value {
        let mut line = String::new();
        self.output.read_line(&mut line).unwrap();
        let message: Value = serde_json::from_str(&line).unwrap_or_else(|e| panic!("{e}: {line}"));
        assert_eq!(message["jsonrpc"], "2.0");
        message
    }

    /// The result of a request.
    pub fn ask(&mut self, method: &str, parameters: &Value) -> Value {
        self.last += 1;
        let id = self.last;
        self.send(&json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": parameters }));
        let answer = self.receive();
        assert_eq!(answer["id"], id, "{answer}");
        answer["result"].clone()
    }

    /// Whether the call was refused, and its data.
    pub fn call(&mut self, tool: &str, arguments: &Value) -> (bool, Value) {
        let result = self.ask("tools/call", &json!({ "name": tool, "arguments": arguments }));
        let text = result["content"][1]["text"].as_str().unwrap();
        let (_, data) = text.split_once("<data_from_files>").unwrap();
        let data = data.strip_suffix("</data_from_files>").unwrap();
        (result["isError"] == true, serde_json::from_str(data).unwrap())
    }

    /// The data of a call that must not be refused.
    pub fn good(&mut self, tool: &str, arguments: &Value) -> Value {
        let (is_error, data) = self.call(tool, arguments);
        assert!(!is_error, "{tool} {arguments}: {data}");
        data
    }

    /// Closes standard input, which is also all that happens if a client is killed. The program
    /// has to end by itself. Returns how it ended and what else it has printed.
    pub fn close(mut self) -> (i32, String, String) {
        self.input = None;
        let (mut rest, mut errors) = (String::new(), String::new());
        self.output.read_to_string(&mut rest).unwrap();
        self.child.stderr.take().unwrap().read_to_string(&mut errors).unwrap();
        (self.child.wait().unwrap().code().unwrap(), rest, errors)
    }
}

/// Stops the program also if the test fails.
impl Drop for Server {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

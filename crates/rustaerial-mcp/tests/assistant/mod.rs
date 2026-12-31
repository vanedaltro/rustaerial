//! A client in the same process, over a pipe in memory.

// Each test program uses only some of it.
#![allow(dead_code)]

use std::fs;
use std::path::Path;

use rmcp::model::{CallToolRequestParams, CallToolResult, ContentBlock};
use rmcp::service::RunningService;
use rmcp::{RoleClient, ServiceExt};
use rustaerial_mcp::Server;
use rustaerial_mcp::answer::{BEGIN, END};
use rustaerial_mcp::folders::Folders;
use rustaerial_mcp::limits::{ANSWER_BYTES, Limits};
use rustaerial_mcp::state::State;
use serde_json::Value;
use tempfile::TempDir;

/// Somebody who asks, and the folder that the server may use.
pub struct Assistant {
    pub client: RunningService<RoleClient, ()>,
    pub folder: TempDir,
}

/// The texts of an answer.
pub struct Said {
    pub is_error: bool,
    pub words: String,
    pub data: Value,
    /// The same as it was sent, because reading a number can change its last bit.
    pub text: String,
    /// A picture, as PNG in base64.
    pub picture: Option<String>,
}

/// The usual limits, but so much time that no slow computer needs it.
pub fn patient() -> Limits {
    let mut limits = Limits::default();
    limits.call_time = std::time::Duration::from_secs(600);
    limits
}

impl Assistant {
    pub async fn new(limits: Limits) -> Self {
        let folder = tempfile::tempdir().unwrap();
        let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/quadrotor.xml");
        fs::copy(example, folder.path().join("quadrotor.xml")).unwrap();
        let folders = Folders::open(&[folder.path().to_owned()]).unwrap();
        let server = Server::new(State::new(folders, limits));
        let (ours, theirs) = tokio::io::duplex(4096);
        tokio::spawn(async move { server.serve(theirs).await.unwrap().waiting().await });
        Self { client: ().serve(ours).await.unwrap(), folder }
    }

    pub async fn call(&self, tool: &'static str, arguments: Value) -> Said {
        let arguments = arguments.as_object().unwrap().clone();
        let request = CallToolRequestParams::new(tool).with_arguments(arguments);
        Said::from(self.client.call_tool(request).await.unwrap())
    }

    /// A call that must not be refused.
    pub async fn ask(&self, tool: &'static str, arguments: Value) -> Said {
        let said = self.call(tool, arguments).await;
        assert!(!said.is_error, "{tool}: {} {}", said.words, said.data);
        said
    }

    pub fn write(&self, name: &str, content: &str) {
        fs::write(self.folder.path().join(name), content).unwrap();
    }
}

impl From<CallToolResult> for Said {
    fn from(result: CallToolResult) -> Self {
        let text = |content: &ContentBlock| Some(content.as_text()?.text.clone());
        let texts: Vec<_> = result.content.iter().filter_map(text).collect();
        let picture = |content: &ContentBlock| Some(content.as_image()?.data.clone());
        let picture = result.content.iter().find_map(picture);
        assert!(texts.iter().map(String::len).sum::<usize>() <= ANSWER_BYTES);
        let data = texts.get(1).map_or(Value::Null, |text| {
            let (_, data) = text.split_once(BEGIN).unwrap();
            serde_json::from_str(data.strip_suffix(END).unwrap()).unwrap()
        });
        Self {
            is_error: result.is_error == Some(true),
            words: texts[0].clone(),
            data,
            text: texts.get(1).cloned().unwrap_or_default(),
            picture,
        }
    }
}

//! The command `mcp`: what can be typed after it, and how the program ends then. The server
//! itself is `rustaerial-mcp`.

use std::path::PathBuf;
use std::process::ExitCode;

use clap::Args;
use rustaerial_mcp::{HttpOptions, HttpServer, McpError, Options, serve_stdio};

use crate::{End, code, complain, fail};

pub const EXAMPLES: &str = "\
An assistant program starts this command itself. Most of them take a setting like this:
  {
    \"mcpServers\": {
      \"rustaerial\": {
        \"command\": \"rustaerial\",
        \"args\": [\"mcp\", \"--folder\", \"/home/me/models\"]
      }
    }
  }

A program that connects by itself, on this computer only:
  rustaerial mcp --folder models --http 8765 --token-file ~/.rustaerial-token
It uses http://127.0.0.1:8765/mcp and sends 'Authorization: Bearer ' with the
content of the file in each request.";

#[derive(Debug, Args)]
pub struct Mcp {
    /// A folder whose files the assistant may read and write, with all that is in it.
    /// Relative paths begin in the first one
    #[arg(long = "folder", required = true, num_args = 1.., value_name = "PATH")]
    folders: Vec<PathBuf>,
    /// Wait for programs on this computer that connect over HTTP, instead of answering the
    /// one that started this. With 0, any free port is taken and named
    #[arg(long, value_name = "PORT", requires = "token_file")]
    http: Option<u16>,
    /// The file with the secret word that they must send. It is made if it does not exist, and
    /// must be outside of the folders
    #[arg(long, value_name = "PATH", requires = "http")]
    token_file: Option<PathBuf>,
}

/// Standard output belongs to the protocol from here on.
pub fn run(arguments: &Mcp, is_json: bool) -> ExitCode {
    if is_json {
        return fail(End::Usage, "error: --json does not work with mcp", &[], is_json);
    }
    let options = Options { folders: arguments.folders.clone(), ..Options::default() };
    let result = match (arguments.http, &arguments.token_file) {
        (Some(port), Some(file)) => {
            serve_http(&options, &HttpOptions { port, token_file: file.clone() })
        }
        _ => serve_stdio(&options),
    };
    let Err(error) = result else { return code(End::Success) };
    let is_usage = matches!(error, McpError::Folder(_) | McpError::Token(_));
    let end = if is_usage { End::Usage } else { End::Other };
    fail(end, &format!("error: {error}"), &[], is_json)
}

/// Goes on until somebody stops the program. The token is only in its file, because what is
/// printed often ends in a log.
fn serve_http(options: &Options, http: &HttpOptions) -> Result<(), McpError> {
    let server = HttpServer::new(options, http)?;
    let file = http.token_file.display();
    complain(&format!("Listening on {}. The token is in {file}.", server.url()));
    server.run(std::future::pending())
}

//! Serves one client over standard input and output.

use std::error::Error;
use std::fmt::{self, Display, Formatter};
use std::io;
use std::path::PathBuf;
use std::time::Duration;

use rmcp::service::{RxJsonRpcMessage, ServerInitializeError, TxJsonRpcMessage};
use rmcp::transport::Transport;
use rmcp::transport::async_rw::AsyncRwTransport;
use rmcp::{RoleServer, ServiceExt};
use tokio::io::{AsyncRead, AsyncWrite};
use tokio::sync::watch;
use tokio::time::{Instant, timeout_at};

use crate::folders::Folders;
use crate::limits::Limits;
use crate::server::Server;
use crate::state::State;

/// As much as the first thread of a program has. Other threads get less, and a model with
/// many levels that the command line can load needs it.
pub(crate) const STACK: usize = 8 << 20;

/// How long work has to end after the client is gone. It looks at least every 100 ms, but not
/// while the system reads a file or a model is compiled. The program ends all the same.
pub(crate) const LAST: Duration = Duration::from_secs(1);

/// How to serve.
#[derive(Clone, Debug, Default)]
pub struct Options {
    /// The only folders whose files are used. Paths that are not complete begin in the first.
    pub folders: Vec<PathBuf>,
    /// What a client may use.
    pub limits: Limits,
}

/// Why a server could not begin, or ended early.
#[derive(Debug)]
#[non_exhaustive]
pub enum McpError {
    /// A folder cannot be used.
    Folder(io::Error),
    /// The file for the token of HTTP cannot be used.
    Token(io::Error),
    /// The system did not give what a server needs.
    System(io::Error),
    /// The client does not speak the protocol.
    Protocol(String),
}

impl Display for McpError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Folder(error) | Self::Token(error) => write!(f, "{error}"),
            Self::System(error) => write!(f, "the server cannot start: {error}"),
            Self::Protocol(problem) => write!(f, "the client does not speak MCP: {problem}"),
        }
    }
}

impl Error for McpError {}

/// Answers the client that started this program, until it closes standard input. Nothing else
/// in the program may write to standard output.
///
/// # Errors
///
/// If a folder cannot be opened, or the client begins with something else than the protocol.
pub fn serve_stdio(options: &Options) -> Result<(), McpError> {
    let folders = Folders::open(&options.folders).map_err(McpError::Folder)?;
    let server = Server::new(State::new(folders, options.limits.clone()));
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .thread_stack_size(STACK)
        .build()
        .map_err(McpError::System)?;
    let (input, output) = (tokio::io::stdin(), tokio::io::stdout());
    let message_bytes = options.limits.message_bytes;
    let result = runtime.block_on(serve(server.clone(), input, output, message_bytes));
    server.stop();
    // A read of standard input that still waits must not keep the program.
    runtime.shutdown_timeout(LAST);
    result
}

async fn serve(
    server: Server,
    input: impl AsyncRead + Send + Unpin + 'static,
    output: impl AsyncWrite + Send + Unpin + 'static,
    message_bytes: usize,
) -> Result<(), McpError> {
    let transport = AsyncRwTransport::<RoleServer, _, _>::new(input, output)
        .with_max_line_length(message_bytes);
    match server.serve(InStep::new(transport)).await {
        Ok(running) => running.waiting().await.map(drop).map_err(|error| {
            // The task that reads messages has panicked.
            McpError::System(io::Error::other(error))
        }),
        // Somebody looked whether the program starts.
        Err(ServerInitializeError::ConnectionClosed(_)) => Ok(()),
        Err(error) => Err(McpError::Protocol(error.to_string())),
    }
}

/// How many messages may wait until the client reads them.
const MOST_UNREAD: usize = 16;
/// How long a client may read nothing while so many wait. After that it counts as gone.
const UNREAD: Duration = Duration::from_secs(60);

/// Reads no further requests while the client does not read the answers. `rmcp` would answer all
/// of them and keep the answers, until there is no more memory.
struct InStep<T> {
    transport: T,
    /// How many messages wait to be written.
    unread: watch::Sender<usize>,
    full_since: Option<Instant>,
}

impl<T> InStep<T> {
    fn new(transport: T) -> Self {
        Self { transport, unread: watch::Sender::new(0), full_since: None }
    }
}

/// Counts a message until it is written or given up.
struct Unread(watch::Sender<usize>);

impl Unread {
    fn new(count: &watch::Sender<usize>) -> Self {
        count.send_modify(|count| *count += 1);
        Self(count.clone())
    }
}

impl Drop for Unread {
    fn drop(&mut self) {
        self.0.send_modify(|count| *count -= 1);
    }
}

impl<T: Transport<RoleServer>> Transport<RoleServer> for InStep<T> {
    type Error = T::Error;

    fn send(
        &mut self,
        message: TxJsonRpcMessage<RoleServer>,
    ) -> impl Future<Output = Result<(), Self::Error>> + Send + 'static {
        let unread = Unread::new(&self.unread);
        let sent = self.transport.send(message);
        async move {
            let result = sent.await;
            drop(unread);
            result
        }
    }

    // It can be given up and called again at any time, so the time is kept outside of it.
    async fn receive(&mut self) -> Option<RxJsonRpcMessage<RoleServer>> {
        let mut unread = self.unread.subscribe();
        let is_full = *unread.borrow() >= MOST_UNREAD;
        if is_full {
            let since = *self.full_since.get_or_insert_with(Instant::now);
            let has_room = unread.wait_for(|count| *count < MOST_UNREAD);
            // `None` means that the client is gone.
            timeout_at(since + UNREAD, has_room).await.ok()?.ok()?;
        }
        self.full_since = None;
        self.transport.receive().await
    }

    fn close(&mut self) -> impl Future<Output = Result<(), Self::Error>> + Send {
        self.transport.close()
    }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};
    use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
    use tokio::time::timeout;

    use super::*;

    /// Longer than anything here should take.
    const LONG: Duration = Duration::from_secs(120);

    /// The client begins to read only when it is stuck itself.
    #[tokio::test]
    async fn answers_that_nobody_reads_do_not_pile_up() {
        const REQUESTS: usize = 3000;
        let folder = tempfile::tempdir().unwrap();
        let folders = Folders::open(&[folder.path().to_owned()]).unwrap();
        let server = Server::new(State::new(folders, Limits::default()));
        let (ours, theirs) = tokio::io::duplex(1 << 12);
        let (input, output) = tokio::io::split(theirs);
        let serving = tokio::spawn(serve(server, input, output, 1 << 20));
        let (read, mut write) = tokio::io::split(ours);
        let mut lines = BufReader::new(read).lines();
        let hello = json!({ "jsonrpc": "2.0", "id": "hello", "method": "initialize", "params": {
            "protocolVersion": "2025-06-18",
            "capabilities": {},
            "clientInfo": { "name": "test", "version": "1" }
        } });
        write.write_all(format!("{hello}\n").as_bytes()).await.unwrap();
        lines.next_line().await.unwrap().unwrap();
        let ready = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
        write.write_all(format!("{ready}\n").as_bytes()).await.unwrap();

        let (sent, mut count) = watch::channel(0);
        let sending = tokio::spawn(async move {
            for id in 0..REQUESTS {
                let uri = "rustaerial://format/aerial.xsd";
                let ask = json!({ "jsonrpc": "2.0", "id": id, "method": "resources/read",
                                  "params": { "uri": uri } });
                write.write_all(format!("{ask}\n").as_bytes()).await.unwrap();
                sent.send_replace(id + 1);
            }
            write
        });
        // Until nothing moves for a while. A slow computer can only make this too early, and
        // then fewer are sent.
        while timeout(Duration::from_secs(1), count.changed()).await.is_ok_and(|it| it.is_ok()) {}
        let stuck = *count.borrow();
        assert!(stuck < REQUESTS / 4, "{stuck} were taken");

        // Nothing is lost.
        let mut answered = vec![false; REQUESTS];
        for _ in 0..REQUESTS {
            let line = timeout(LONG, lines.next_line()).await.unwrap().unwrap().unwrap();
            let answer: Value = serde_json::from_str(&line).unwrap();
            let id = usize::try_from(answer["id"].as_u64().unwrap()).unwrap();
            assert!(answer["result"].is_object() && !std::mem::replace(&mut answered[id], true));
        }
        drop((sending.await.unwrap(), lines));
        timeout(LONG, serving).await.unwrap().unwrap().unwrap();
    }
}

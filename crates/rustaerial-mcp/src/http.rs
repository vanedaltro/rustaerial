//! Serves clients on this computer over HTTP, only if somebody asks for it.
//!
//! `rmcp` speaks the protocol. What stands before it is here, because every program on the
//! computer can connect, and so can every web page that somebody opens in a browser:
//!
//! - It listens on 127.0.0.1 only.
//! - A request needs a token, which is made from random numbers of the system and is only in
//!   a file that no other user can read.
//! - The `Host` must be this address. Otherwise a web page could give its own name this
//!   address and would then count as the same site.
//! - A request with an `Origin` comes from a web page and is refused.
//!
//! All of this is asked before anything else of a request is read. Whoever is refused has to
//! connect again, and a client that does not read its answer is sent away. So nobody without the
//! token can keep the others out for long.

use std::convert::Infallible;
use std::fs::{File, OpenOptions};
use std::hint::black_box;
use std::io::{self, ErrorKind, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpListener};
use std::path::{Path, PathBuf};
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll, ready};
use std::time::Duration;

use http_body_util::combinators::BoxBody;
use http_body_util::{BodyExt, Full};
use hyper::body::{Bytes, Incoming};
use hyper::header::{
    AUTHORIZATION, CONNECTION, CONTENT_TYPE, HOST, HeaderMap, HeaderName, HeaderValue, ORIGIN,
    WWW_AUTHENTICATE,
};
use hyper::server::conn::http1;
use hyper::service::service_fn;
use hyper::{Method, Request, Response, StatusCode};
use hyper_util::rt::{TokioIo, TokioTimer};
use rmcp::transport::streamable_http_server::session::local::LocalSessionManager;
use rmcp::transport::streamable_http_server::{StreamableHttpServerConfig, StreamableHttpService};
use tokio::io::{AsyncRead, AsyncWrite, ReadBuf};
use tokio::net::TcpStream;
use tokio::runtime::Runtime;
use tokio::sync::Semaphore;
use tokio::time::{Sleep, sleep};

use crate::folders::Folders;
use crate::limits::Limits;
use crate::server::Server;
use crate::state::State;
use crate::stdio::{LAST, McpError, Options, STACK};

/// The only path that is served.
const PATH: &str = "/mcp";

/// How long a connection may take for the lines before a request. Otherwise a few that say
/// nothing would keep all others out.
const HEADERS: Duration = Duration::from_secs(10);
/// How long a client may take nothing of an answer that waits for it.
const ANSWER: Duration = Duration::from_secs(10);
/// The most bytes of the lines before a request.
const HEADER_BYTES: usize = 32 << 10;

/// The name under which `rmcp` keeps a client.
const SESSION: HeaderName = HeaderName::from_static("mcp-session-id");

/// The shortest token that is taken from a file. Those that are made here have 64 letters.
const SHORTEST: usize = 32;
const LONGEST: usize = 1024;

type Reply = Response<BoxBody<Bytes, Infallible>>;
type Protocol = StreamableHttpService<Server, LocalSessionManager>;

/// Where to listen, and where the token is.
#[derive(Clone, Debug)]
pub struct HttpOptions {
    /// The port, or 0 for any that is free.
    pub port: u16,
    /// The file with the token. If there is none, it is made. It must not be in one of the
    /// folders that assistants may use.
    pub token_file: PathBuf,
}

/// A server that listens already, but does not answer before [`run`](Self::run).
pub struct HttpServer {
    server: Server,
    limits: Limits,
    listener: TcpListener,
    address: SocketAddr,
    gate: Gate,
    runtime: Runtime,
}

impl HttpServer {
    /// Opens the folders, the token and the port.
    ///
    /// # Errors
    ///
    /// If one of them cannot be used.
    pub fn new(options: &Options, http: &HttpOptions) -> Result<Self, McpError> {
        let folders = Folders::open(&options.folders).map_err(McpError::Folder)?;
        let token = token(&http.token_file, &folders).map_err(|error| {
            let text = format!("the file for the token, {}: {error}", http.token_file.display());
            McpError::Token(io::Error::new(error.kind(), text))
        })?;
        let listener =
            TcpListener::bind((Ipv4Addr::LOCALHOST, http.port)).map_err(McpError::System)?;
        listener.set_nonblocking(true).map_err(McpError::System)?;
        let address = listener.local_addr().map_err(McpError::System)?;
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .thread_stack_size(STACK)
            .build()
            .map_err(McpError::System)?;
        Ok(Self {
            server: Server::new(State::new(folders, options.limits.clone())),
            limits: options.limits.clone(),
            listener,
            address,
            gate: Gate { port: address.port(), token },
            runtime,
        })
    }

    /// What clients connect to.
    #[must_use]
    pub fn url(&self) -> String {
        format!("http://{}{PATH}", self.address)
    }

    /// Answers clients until `end`, then stops all their work.
    ///
    /// # Errors
    ///
    /// If the system does not let the server wait for connections.
    pub fn run(self, end: impl Future<Output = ()>) -> Result<(), McpError> {
        let Self { server, limits, listener, gate, runtime, .. } = self;
        let config = StreamableHttpServerConfig::default()
            .with_allowed_hosts(gate.hosts())
            .enforce_origin_validation()
            .with_max_request_body_bytes(limits.message_bytes);
        let stop = config.cancellation_token.clone();
        let own = server.clone();
        let sessions = Arc::<LocalSessionManager>::default();
        let protocol =
            StreamableHttpService::new(move || Ok(own.clone()), Arc::clone(&sessions), config);
        let desk = Arc::new(Desk { gate, protocol, sessions, clients: limits.clients });
        let result = runtime.block_on(async {
            let listener = tokio::net::TcpListener::from_std(listener).map_err(McpError::System)?;
            tokio::select! {
                () = accept(&listener, &desk, limits.connections) => {}
                () = end => {}
            }
            Ok(())
        });
        stop.cancel();
        server.stop();
        runtime.shutdown_timeout(LAST);
        result
    }
}

async fn accept(listener: &tokio::net::TcpListener, desk: &Arc<Desk>, connections: usize) {
    let places = Arc::new(Semaphore::new(connections));
    loop {
        // Those that find no place wait in the system. Nobody closes the places.
        let Ok(place) = Arc::clone(&places).acquire_owned().await else { return };
        let Ok((stream, _)) = listener.accept().await else {
            // Most often there are too many open files, which does not change at once.
            tokio::time::sleep(Duration::from_millis(50)).await;
            continue;
        };
        let desk = Arc::clone(desk);
        tokio::spawn(async move {
            let answer = service_fn(|request| {
                let desk = Arc::clone(&desk);
                async move { Ok::<_, Infallible>(desk.answer(request).await) }
            });
            let connection = http1::Builder::new()
                .timer(TokioTimer::new())
                .header_read_timeout(HEADERS)
                .max_buf_size(HEADER_BYTES)
                .serve_connection(TokioIo::new(Impatient { stream, stuck: None }), answer);
            // An error means that the client is gone or speaks no HTTP.
            let _ = connection.await;
            drop(place);
        });
    }
}

/// A connection that fails if the client takes nothing for too long. `hyper` has no limit for
/// this. It would wait for ever, and the connection would keep its place.
struct Impatient {
    stream: TcpStream,
    /// Runs while an answer waits.
    stuck: Option<Pin<Box<Sleep>>>,
}

impl Impatient {
    fn write<T>(
        &mut self,
        context: &mut Context<'_>,
        write: impl FnOnce(Pin<&mut TcpStream>, &mut Context<'_>) -> Poll<io::Result<T>>,
    ) -> Poll<io::Result<T>> {
        let done = write(Pin::new(&mut self.stream), context);
        if done.is_ready() {
            self.stuck = None;
            return done;
        }
        let stuck = self.stuck.get_or_insert_with(|| Box::pin(sleep(ANSWER)));
        ready!(stuck.as_mut().poll(context));
        Poll::Ready(Err(ErrorKind::TimedOut.into()))
    }
}

impl AsyncRead for Impatient {
    fn poll_read(
        mut self: Pin<&mut Self>,
        context: &mut Context<'_>,
        buffer: &mut ReadBuf<'_>,
    ) -> Poll<io::Result<()>> {
        Pin::new(&mut self.stream).poll_read(context, buffer)
    }
}

impl AsyncWrite for Impatient {
    fn poll_write(
        mut self: Pin<&mut Self>,
        context: &mut Context<'_>,
        bytes: &[u8],
    ) -> Poll<io::Result<usize>> {
        self.write(context, |stream, context| stream.poll_write(context, bytes))
    }

    fn poll_write_vectored(
        mut self: Pin<&mut Self>,
        context: &mut Context<'_>,
        parts: &[io::IoSlice<'_>],
    ) -> Poll<io::Result<usize>> {
        self.write(context, |stream, context| stream.poll_write_vectored(context, parts))
    }

    fn is_write_vectored(&self) -> bool {
        self.stream.is_write_vectored()
    }

    fn poll_flush(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<io::Result<()>> {
        self.write(context, AsyncWrite::poll_flush)
    }

    fn poll_shutdown(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<io::Result<()>> {
        self.write(context, AsyncWrite::poll_shutdown)
    }
}

/// Answers the requests of all connections.
struct Desk {
    gate: Gate,
    protocol: Protocol,
    sessions: Arc<LocalSessionManager>,
    clients: usize,
}

impl Desk {
    async fn answer(&self, mut request: Request<Incoming>) -> Reply {
        if let Err(refusal) = self.gate.check(&request) {
            return refusal;
        }
        if request.uri().path() != PATH {
            return refuse(StatusCode::NOT_FOUND, "Only the path /mcp is served.");
        }
        // Nothing behind this can write the token into a log.
        request.headers_mut().remove(AUTHORIZATION);
        // Only a new client has no name yet, or one that needs none.
        let is_new = request.method() == Method::POST && !request.headers().contains_key(SESSION);
        if is_new && self.sessions.sessions.read().await.len() >= self.clients {
            return refuse(
                StatusCode::SERVICE_UNAVAILABLE,
                "There are too many clients. One that says nothing is forgotten after 5 minutes.",
            );
        }
        self.protocol.handle(request).await
    }
}

/// Decides who may ask.
struct Gate {
    port: u16,
    token: String,
}

impl Gate {
    fn hosts(&self) -> [String; 2] {
        ["127.0.0.1", "localhost"].map(|name| format!("{name}:{}", self.port))
    }

    fn check<B>(&self, request: &Request<B>) -> Result<(), Reply> {
        let headers = request.headers();
        let is_ours = |host: &str| self.hosts().iter().any(|own| own.eq_ignore_ascii_case(host));
        // The first line of a request can name a host too, but no client of a server does it.
        if request.uri().authority().is_some() || !only(headers, &HOST).is_some_and(is_ours) {
            let text = "The host of the request is not the address of this server.";
            return Err(refuse(StatusCode::FORBIDDEN, text));
        }
        if headers.contains_key(ORIGIN) {
            return Err(refuse(StatusCode::FORBIDDEN, "Web pages may not use this server."));
        }
        let given = only(headers, &AUTHORIZATION).and_then(|value| value.split_once(' '));
        let is_right = given.is_some_and(|(kind, token)| {
            kind.eq_ignore_ascii_case("bearer") && is_same(token.trim(), &self.token)
        });
        if is_right {
            return Ok(());
        }
        let text = "The token is missing or wrong. Each request needs the header \
                    'Authorization: Bearer TOKEN', with the content of the file that was given \
                    with --token-file.";
        let mut refusal = refuse(StatusCode::UNAUTHORIZED, text);
        refusal.headers_mut().insert(WWW_AUTHENTICATE, HeaderValue::from_static("Bearer"));
        Err(refusal)
    }
}

/// The value of a header that is there once. With two of them, others could read another one.
fn only<'h>(headers: &'h HeaderMap, name: &HeaderName) -> Option<&'h str> {
    let mut all = headers.get_all(name).iter();
    let first = all.next()?;
    if all.next().is_some() { None } else { first.to_str().ok() }
}

/// Looks at all letters, also after one that is wrong. Otherwise the time would tell how many
/// are right. The length is no secret.
fn is_same(given: &str, expected: &str) -> bool {
    let differences = given.bytes().zip(expected.bytes()).map(|(a, b)| a ^ b);
    given.len() == expected.len() && differences.fold(0, |all, one| black_box(all | one)) == 0
}

/// Says no and ends the connection, so that nobody can send one wrong request after the other.
fn refuse(status: StatusCode, text: &'static str) -> Reply {
    let mut reply = Response::new(Full::new(Bytes::from_static(text.as_bytes())).boxed());
    *reply.status_mut() = status;
    let kind = HeaderValue::from_static("text/plain; charset=utf-8");
    reply.headers_mut().insert(CONTENT_TYPE, kind);
    reply.headers_mut().insert(CONNECTION, HeaderValue::from_static("close"));
    reply
}

/// The token in this file, which is made if there is none.
fn token(path: &Path, folders: &Folders) -> io::Result<String> {
    let invalid = |text: &str| io::Error::new(ErrorKind::InvalidInput, text);
    let name = path.file_name().ok_or_else(|| invalid("it is no path of a file"))?;
    let folder = path.parent().filter(|folder| !folder.as_os_str().is_empty());
    let mut real = folder.unwrap_or(Path::new(".")).canonicalize()?.join(name);
    if let Ok(target) = real.canonicalize() {
        real = target;
    }
    // A message about a file that is no model can show a part of it.
    if folders.hold(&real) {
        return Err(invalid("it must not be in a folder that assistants may use"));
    }
    let mut random = [0; 32];
    getrandom::fill(&mut random).map_err(io::Error::other)?;
    let mut options = OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    match options.open(&real) {
        Ok(mut file) => {
            let digit = |four: u8| char::from(b"0123456789abcdef"[usize::from(four)]);
            let token: String =
                random.iter().flat_map(|byte| [digit(byte >> 4), digit(byte & 15)]).collect();
            writeln!(file, "{token}")?;
            Ok(token)
        }
        Err(error) if error.kind() == ErrorKind::AlreadyExists => read_token(&real),
        Err(error) => Err(error),
    }
}

/// A token that is there already, so that clients need no new one after each start.
fn read_token(path: &Path) -> io::Result<String> {
    let invalid = |text: String| io::Error::new(ErrorKind::InvalidData, text);
    // Opening a pipe would wait.
    if !path.metadata()?.is_file() {
        return Err(invalid("it is not a file".into()));
    }
    let file = File::open(path)?;
    #[cfg(unix)]
    if std::os::unix::fs::PermissionsExt::mode(&file.metadata()?.permissions()) & 0o077 != 0 {
        let text = "other users can read or change it; take that from them with chmod 600";
        return Err(invalid(text.into()));
    }
    let mut content = String::new();
    file.take(LONGEST as u64 + 1).read_to_string(&mut content)?;
    let token = content.trim();
    let is_token = (SHORTEST..=LONGEST).contains(&token.len())
        && token.bytes().all(|letter| letter.is_ascii_graphic());
    if !is_token {
        return Err(invalid(format!(
            "it has no token, which is a word of {SHORTEST} to {LONGEST} letters; name a file \
             that does not exist, and it is made"
        )));
    }
    Ok(token.to_owned())
}

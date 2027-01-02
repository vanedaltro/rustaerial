//! Work that takes longer than a message. It has threads of its own, so that the server still
//! hears a client that cancels, and it always ends: after its time, after a cancellation, and
//! when the client is gone.

use std::fmt::{self, Display, Formatter};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use rmcp::RoleServer;
use rmcp::model::ProgressNotificationParam;
use rmcp::service::RequestContext;
use tokio::sync::{Semaphore, watch};
use tokio::time::{MissedTickBehavior, interval, timeout};

use crate::answer::{Answer, Refusal};
use crate::folders::Guarded;
use crate::state::State;

/// How often a client hears of progress, at most.
const PROGRESS: Duration = Duration::from_millis(250);

/// Why work has to stop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Why {
    /// The client cancelled the call or is gone. Nobody waits for the result.
    Cancelled,
    /// The time is over. The client gets what there is.
    TimeUp,
}

impl Display for Why {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Cancelled => "the call was cancelled",
            Self::TimeUp => "the time limit of the call was reached",
        })
    }
}

/// Tells work to stop. All clones are the same one.
#[derive(Clone, Debug, Default)]
pub struct Stop {
    is_cancelled: Arc<AtomicBool>,
    /// That of the whole server.
    server: Option<Arc<AtomicBool>>,
    until: Option<Instant>,
}

impl Stop {
    /// Another one, which stops with this one, and at the latest after this time.
    fn child(&self, time: Duration) -> Self {
        Self {
            is_cancelled: Arc::default(),
            server: Some(Arc::clone(&self.is_cancelled)),
            // A time that no clock can show is no limit.
            until: Instant::now().checked_add(time),
        }
    }

    /// Asks the work to stop.
    pub fn cancel(&self) {
        self.is_cancelled.store(true, Ordering::Relaxed);
    }

    /// Why the work has to stop now, if it has to.
    #[must_use]
    pub fn why(&self) -> Option<Why> {
        let is_set = |flag: &Arc<AtomicBool>| flag.load(Ordering::Relaxed);
        if is_set(&self.is_cancelled) || self.server.as_ref().is_some_and(is_set) {
            return Some(Why::Cancelled);
        }
        self.until.is_some_and(|until| Instant::now() >= until).then_some(Why::TimeUp)
    }
}

/// Cancels when it goes away, also if the server drops a request without a word.
struct CancelOnDrop(Stop);

impl Drop for CancelOnDrop {
    fn drop(&mut self) {
        self.0.cancel();
    }
}

#[derive(Clone, Debug)]
struct Progress {
    done: f64,
    total: f64,
    message: String,
}

/// What a tool has while it works.
pub struct Call {
    /// The state of the server.
    pub state: Arc<State>,
    stop: Stop,
    progress: watch::Sender<Option<Progress>>,
}

#[cfg(test)]
impl Call {
    /// One without a client, which has to stop already or has no end.
    pub(crate) fn alone(state: &Arc<State>, is_stopped: bool) -> Self {
        let stop = Stop::default();
        if is_stopped {
            stop.cancel();
        }
        Self { state: Arc::clone(state), stop, progress: watch::channel(None).0 }
    }
}

impl Call {
    /// The files that this call may use. The limit on their bytes is for all that are read
    /// through the same one, so a call takes only one.
    #[must_use]
    pub fn files(&self) -> Guarded {
        Guarded::new(Arc::clone(&self.state.folders), &self.state.limits, self.stop.clone())
    }

    /// Why the call has to stop now, if it has to. A tool that can take long asks at least
    /// every 100 ms.
    #[must_use]
    pub fn must_stop(&self) -> Option<Why> {
        self.stop.why()
    }

    /// Tells other threads whether the call has to stop, for work that asks by itself.
    pub fn stop(&self) -> impl Fn() -> bool + Send + Sync + use<> {
        let stop = self.stop.clone();
        move || stop.why().is_some()
    }

    /// Ends a tool that has to stop and has nothing to show.
    ///
    /// # Errors
    ///
    /// If it has to stop now.
    pub fn go_on(&self) -> Result<(), Refusal> {
        // The client hears the reason from `perform`.
        self.must_stop().map_or(Ok(()), |why| Err(Refusal::new(why.to_string())))
    }

    /// Says how far the work is. It never waits for the client, and can be called at any rate:
    /// only the newest is sent. `done` must grow. The message must not have text from files.
    pub fn progress(&self, done: f64, total: f64, message: impl Into<String>) {
        self.progress.send_replace(Some(Progress { done, total, message: message.into() }));
    }
}

/// The places for calls.
#[derive(Debug)]
pub struct Places {
    at_once: Arc<Semaphore>,
    waiting: Semaphore,
}

impl Places {
    /// So many calls at once, and so many that wait.
    #[must_use]
    pub fn new(at_once: usize, waiting: usize) -> Self {
        Self { at_once: Arc::new(Semaphore::new(at_once)), waiting: Semaphore::new(waiting) }
    }
}

/// Runs `work` on another thread and waits for it.
///
/// # Errors
///
/// What `work` refuses, or that it had no place, had to stop or panicked.
pub async fn perform(
    state: &Arc<State>,
    context: &RequestContext<RoleServer>,
    work: impl FnOnce(&Call) -> Result<Answer, Refusal> + Send + 'static,
) -> Result<Answer, Refusal> {
    let cancelled = || Refusal::new("The call was cancelled.");
    let place = {
        let Ok(_waiting) = state.places.waiting.try_acquire() else {
            return Err(Refusal::new(
                "The server has too many calls at once. Wait for the others, then call again.",
            ));
        };
        tokio::select! {
            place = Arc::clone(&state.places.at_once).acquire_owned() => {
                place.map_err(|_| cancelled())?
            }
            () = context.ct.cancelled() => return Err(cancelled()),
        }
    };
    let stop = state.stop.child(state.limits.call_time);
    let _guard = CancelOnDrop(stop.clone());
    let (progress, mut news) = watch::channel(None);
    let call = Call { state: Arc::clone(state), stop: stop.clone(), progress };
    let mut task = tokio::task::spawn_blocking(move || {
        let result = work(&call);
        // Work that was cancelled keeps its place until it has really ended.
        drop(place);
        result
    });

    let token = context.meta.get_progress_token();
    let mut ticks = interval(PROGRESS);
    ticks.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut last = f64::NEG_INFINITY;
    let result = loop {
        tokio::select! {
            result = &mut task => break result,
            () = context.ct.cancelled(), if stop.why() != Some(Why::Cancelled) => stop.cancel(),
            _ = ticks.tick(), if token.is_some() => {
                let Some(token) = &token else { continue };
                let newest = news.borrow_and_update().clone();
                // The protocol forbids to say the same number twice.
                let Some(newest) = newest.filter(|newest| newest.done > last) else { continue };
                last = newest.done;
                let note = ProgressNotificationParam::new(token.clone(), newest.done)
                    .with_total(newest.total)
                    .with_message(newest.message);
                // A client that does not read misses it, and can still cancel.
                let _ = timeout(PROGRESS, context.peer.notify_progress(note)).await;
            }
        }
    };
    match result {
        Ok(Err(refusal)) => Err(match stop.why() {
            // The error is most often only what followed from this.
            Some(Why::TimeUp) => Refusal::new(format!(
                "The call took longer than {} s, the most for one call, and was stopped.",
                state.limits.call_time.as_secs_f64()
            )),
            Some(Why::Cancelled) => cancelled(),
            None => refusal,
        }),
        Ok(answer) => answer,
        Err(_) => Err(Refusal::new(
            "The server has made a mistake and could not finish. Its error output says more.",
        )),
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;
    use std::sync::atomic::AtomicUsize;
    use std::thread::sleep;

    use rmcp::model::{
        CallToolRequest, CallToolRequestParams, CallToolResponse, ClientRequest,
        ServerCapabilities, ServerConfig, ServerResult,
    };
    use rmcp::service::{NotificationContext, PeerRequestOptions, RequestHandle, RunningService};
    use rmcp::{ClientHandler, ErrorData, RoleClient, ServerHandler, ServiceExt};

    use super::*;
    use crate::folders::Folders;
    use crate::limits::Limits;

    /// Longer than any test should take, for what has to happen sooner or later.
    const LONG: Duration = Duration::from_secs(120);

    /// Its only tool works until it is told to stop, whatever its name is.
    #[derive(Clone)]
    struct Endless {
        state: Arc<State>,
        working: Arc<AtomicUsize>,
    }

    impl ServerHandler for Endless {
        fn get_info(&self) -> ServerConfig {
            ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
        }

        async fn call_tool(
            &self,
            request: CallToolRequestParams,
            context: RequestContext<RoleServer>,
        ) -> Result<CallToolResponse, ErrorData> {
            let working = Arc::clone(&self.working);
            let result = perform(&self.state, &context, move |call| {
                assert_ne!(request.name, "panic");
                working.fetch_add(1, Ordering::SeqCst);
                let mut done = 0.0;
                while call.must_stop().is_none() {
                    done += 1.0;
                    call.progress(done, 1e9, "still working");
                    sleep(Duration::from_millis(1));
                }
                working.fetch_sub(1, Ordering::SeqCst);
                if request.name == "refuse" {
                    return Err(Refusal::new("What followed from the stop."));
                }
                Ok(Answer::new("As far as it came."))
            });
            Ok(result.await.map_or_else(Refusal::into_result, Answer::into_result).into())
        }
    }

    #[derive(Clone, Default)]
    struct Client(Arc<Mutex<Vec<f64>>>);

    impl ClientHandler for Client {
        fn on_progress(
            &self,
            note: ProgressNotificationParam,
            _: NotificationContext<RoleClient>,
        ) -> impl Future<Output = ()> + Send + '_ {
            self.0.lock().unwrap().push(note.progress);
            std::future::ready(())
        }
    }

    struct Pair {
        server: Endless,
        client: RunningService<RoleClient, Client>,
        serving: RunningService<RoleServer, Endless>,
    }

    impl Pair {
        async fn new(limits: Limits) -> Self {
            let folders = Folders::open(&[std::env::temp_dir()]).unwrap();
            let state = Arc::new(State::new(folders, limits));
            let server = Endless { state, working: Arc::default() };
            let (ours, theirs) = tokio::io::duplex(1 << 16);
            let (serving, client) =
                tokio::join!(server.clone().serve(ours), Client::default().serve(theirs));
            Self { server, client: client.unwrap(), serving: serving.unwrap() }
        }

        async fn send(&self, name: &'static str) -> RequestHandle<RoleClient> {
            let request = CallToolRequest::new(CallToolRequestParams::new(name));
            let request = ClientRequest::CallToolRequest(request);
            let options = PeerRequestOptions::no_options();
            self.client.send_cancellable_request(request, options).await.unwrap()
        }

        async fn until(&self, is_done: impl Fn(&Self) -> bool) {
            timeout(LONG, async {
                while !is_done(self) {
                    tokio::time::sleep(Duration::from_millis(1)).await;
                }
            })
            .await
            .unwrap();
        }

        fn working(&self) -> usize {
            self.server.working.load(Ordering::SeqCst)
        }
    }

    async fn text(request: RequestHandle<RoleClient>) -> String {
        let answer = timeout(LONG, request.await_response()).await.unwrap().unwrap();
        let ServerResult::CallToolResult(result) = answer else { panic!("{answer:?}") };
        result.content[0].as_text().unwrap().text.clone()
    }

    fn limits(time: Duration) -> Limits {
        Limits { call_time: time, calls_at_once: 1, calls_waiting: 1, ..Limits::default() }
    }

    #[tokio::test]
    async fn work_ends_at_its_time_with_what_it_has() {
        let pair = Pair::new(limits(Duration::from_millis(20))).await;
        assert_eq!(text(pair.send("work").await).await, "As far as it came.");
        let refused = text(pair.send("refuse").await).await;
        assert_eq!(
            refused,
            "The call took longer than 0.02 s, the most for one call, and was stopped."
        );
    }

    #[tokio::test]
    async fn work_that_is_cancelled_ends_and_makes_room() {
        let pair = Pair::new(limits(LONG * 10)).await;
        let first = pair.send("work").await;
        pair.until(|pair| pair.working() == 1).await;
        // One waits, and there is no room for a third.
        let second = pair.send("work").await;
        pair.until(|pair| pair.server.state.places.waiting.available_permits() == 0).await;
        assert!(text(pair.send("work").await).await.contains("too many calls"));
        // The one that waits can be cancelled as well.
        second.cancel(None).await.unwrap();
        pair.until(|pair| pair.server.state.places.waiting.available_permits() == 1).await;
        first.cancel(None).await.unwrap();
        pair.until(|pair| pair.working() == 0).await;
        pair.until(|pair| pair.server.state.places.at_once.available_permits() == 1).await;
    }

    #[tokio::test]
    async fn progress_is_reported_and_grows() {
        let pair = Pair::new(limits(LONG * 10)).await;
        // The client of rmcp asks for progress in every request.
        let request = pair.send("work").await;
        let seen = |pair: &Pair| pair.client.service().0.lock().unwrap().clone();
        pair.until(|pair| seen(pair).len() >= 3).await;
        assert!(seen(&pair).is_sorted_by(|a, b| a < b), "{:?}", seen(&pair));
        request.cancel(None).await.unwrap();
        pair.until(|pair| pair.working() == 0).await;
    }

    #[tokio::test]
    async fn a_client_that_is_gone_leaves_no_work() {
        let Pair { server, client, serving } = Pair::new(limits(LONG * 10)).await;
        let pair = Pair { server: server.clone(), client, serving };
        let _request = pair.send("work").await;
        pair.until(|pair| pair.working() == 1).await;
        let Pair { client, serving, .. } = pair;
        // As if its process was killed: its end of the pipe goes away.
        client.cancel().await.unwrap();
        timeout(LONG, serving.waiting()).await.unwrap().unwrap();
        timeout(LONG, async {
            while server.working.load(Ordering::SeqCst) > 0 {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await
        .unwrap();
    }

    #[tokio::test]
    async fn a_panic_is_a_refusal_and_frees_the_place() {
        let pair = Pair::new(limits(Duration::from_millis(20))).await;
        for _ in 0..3 {
            assert!(text(pair.send("panic").await).await.contains("made a mistake"));
        }
        assert_eq!(text(pair.send("work").await).await, "As far as it came.");
    }

    #[test]
    fn the_server_stops_all_work() {
        let server = Stop::default();
        let [one, other] = [LONG, Duration::ZERO].map(|time| server.child(time));
        assert_eq!((one.why(), other.why()), (None, Some(Why::TimeUp)));
        server.cancel();
        assert_eq!((one.why(), other.why()), (Some(Why::Cancelled), Some(Why::Cancelled)));
        assert_eq!(server.child(Duration::MAX).why(), Some(Why::Cancelled));
    }
}

//! The thread that draws, and [`sketch`], which draws only lines and needs no graphics card.

pub mod sketch;
mod solid;

#[doc(hidden)]
pub use rustaerial_render::can_test;
pub use sketch::{Sketch, Subject, Tone};

use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{Builder, JoinHandle};
use std::time::Duration;
use std::{fmt, io};

use rustaerial_math::{Frame, Quat, Vec3};
use rustaerial_model::scene::Scene;
use rustaerial_model::{Model, State};
use rustaerial_render::{
    Camera, Driver, Gpu, Image, Overlay, PixelOrder, RenderError, Renderer, World,
};
use rustaerial_session::{Moment, Reader, Session, SessionError};

use crate::Orbit;
use crate::marks::{self, Mark, Marks, Place, Scales};

/// How long to wait before a card that is gone is looked for again.
const RETRY: Duration = Duration::from_secs(1);

/// How something is shown that nobody simulates.
#[derive(Clone, Debug, PartialEq)]
pub struct Still {
    /// Where its first body is. It needs a free joint.
    pub pose: Frame<f64>,
    /// What is drawn on top.
    pub overlay: Overlay,
}

/// What the user wants to see.
#[derive(Clone, Debug)]
pub struct View {
    /// The width and height in pixels. Nothing is drawn while one of them is zero.
    pub size: [u32; 2],
    /// How its pixels have their colours.
    pub order: PixelOrder,
    /// Where it is seen from.
    pub orbit: Orbit,
    /// An earlier moment. Without one, the picture shows the present.
    pub moment: Option<Arc<Moment>>,
    /// For a scene without a simulation. It then replaces all of the following.
    pub still: Option<Arc<Still>>,
    /// What is drawn on top.
    pub marks: Marks,
    /// The body that stands out.
    pub chosen: Option<usize>,
    /// Where the vehicles were before, for their trails.
    pub trail: Arc<Vec<Place>>,
}

impl View {
    /// Whether both give the same picture, if the present is the same.
    fn is_same(&self, other: &Self) -> bool {
        let id = |view: &Self| view.moment.as_ref().map(|moment| moment.id());
        self.size == other.size
            && self.order == other.order
            && self.orbit == other.orbit
            && id(self) == id(other)
            && self.still == other.still
            && self.marks == other.marks
            && self.chosen == other.chosen
            && (!self.marks.has(Mark::Trails) || Arc::ptr_eq(&self.trail, &other.trail))
    }
}

/// What was drawn.
#[derive(Clone, Debug)]
pub struct Picture {
    /// The pixels, in the order of colours that the view asks for.
    pub image: Image,
    /// The moment that it shows, if there is a simulation.
    pub moment: Option<Arc<Moment>>,
    /// Where it was seen from, for finding what is under the pointer.
    pub camera: Camera,
}

/// Where the threads leave things for each other. Each of them holds it only to swap a few
/// pointers or to copy a view, so nobody waits for long.
struct Desk {
    /// The present of a simulation.
    moment: Option<Arc<Moment>>,
    view: View,
    /// Whether another picture is needed: another moment, another view, or another try.
    has_news: bool,
    /// The last picture, until somebody takes it.
    picture: Option<Result<Picture, RenderError>>,
    is_closed: bool,
}

struct Shared {
    desk: Mutex<Desk>,
    changed: Condvar,
}

impl Shared {
    fn desk(&self) -> MutexGuard<'_, Desk> {
        // Everything on it is whole at any time, whatever a thread did that panicked.
        self.desk.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// A renderer on its own thread. The thread ends when this is dropped.
pub struct Drawing {
    shared: Arc<Shared>,
    focus: (Vec3<f64>, f64),
    scales: Option<Scales>,
    left_out: Vec<String>,
    thread: Option<JoinHandle<()>>,
}

impl fmt::Debug for Drawing {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Drawing").finish_non_exhaustive()
    }
}

impl Drawing {
    /// Starts to draw copy 0 of a session. `tell` is called from the drawing thread each
    /// time there is something to [`take`](Self::take).
    ///
    /// The graphics card is opened by the thread, so a machine without one gives an error
    /// in place of a picture.
    ///
    /// # Errors
    ///
    /// [`SessionError::Engine`] if the session cannot be drawn at all, or the system gives
    /// no thread.
    pub fn start(
        session: &Session,
        driver: Driver,
        tell: impl Fn() + Send + 'static,
    ) -> Result<Self, SessionError> {
        let mut world = World::new(Arc::clone(session.model()), session.scene())?;
        let moment = Arc::new(session.moment());
        let mut mover = Mover::new(&moment)?;
        mover.go(&mut world, &moment)?;
        let scales = Scales::new(&moment, world.focus().1)?;
        Self::begin(world, Motion::Simulated(Box::new(mover), scales), Some(moment), driver, tell)
    }

    /// The same for a scene that nobody simulates. Its [`Still`] is in the [`View`].
    ///
    /// # Errors
    ///
    /// As those of [`start`](Self::start).
    pub fn still(
        model: &Arc<Model<f64>>,
        scene: &Scene,
        driver: Driver,
        tell: impl Fn() + Send + 'static,
    ) -> Result<Self, SessionError> {
        let mut world = World::new(Arc::clone(model), scene)?;
        let state = State::new(model);
        world.update(&state)?;
        Self::begin(world, Motion::Still(Box::new(state)), None, driver, tell)
    }

    fn begin(
        world: World,
        motion: Motion,
        moment: Option<Arc<Moment>>,
        driver: Driver,
        tell: impl Fn() + Send + 'static,
    ) -> Result<Self, SessionError> {
        let focus = world.focus();
        let scales = match &motion {
            Motion::Simulated(_, scales) => Some(*scales),
            Motion::Still(_) => None,
        };
        let left_out = world.left_out().to_vec();
        let view = View {
            size: [0; 2],
            order: PixelOrder::default(),
            orbit: Orbit::around(focus.0, focus.1),
            moment: None,
            still: None,
            marks: Marks::default(),
            chosen: None,
            trail: Arc::default(),
        };
        let shared = Arc::new(Shared {
            desk: Mutex::new(Desk {
                moment,
                view: view.clone(),
                has_news: true,
                picture: None,
                is_closed: false,
            }),
            changed: Condvar::new(),
        });
        let theirs = Arc::clone(&shared);
        let thread = Builder::new()
            .name("drawing".into())
            .spawn(move || draw(&theirs, Artist::new(world, motion, driver), view, &tell))
            .map_err(|error: io::Error| SessionError::Engine(error.to_string()))?;
        Ok(Self { shared, focus, scales, left_out, thread: Some(thread) })
    }

    /// The middle and radius of a sphere around all that moves, at the start.
    #[must_use]
    pub fn focus(&self) -> (Vec3<f64>, f64) {
        self.focus
    }

    /// How large forces and the like are drawn, if there is a simulation.
    #[must_use]
    pub fn scales(&self) -> Option<&Scales> {
        self.scales.as_ref()
    }

    /// What the model has and pictures do not show, for people.
    #[must_use]
    pub fn left_out(&self) -> &[String] {
        &self.left_out
    }

    /// A function that the simulation calls to show how it is now. It swaps a pointer and
    /// never waits for the drawing.
    pub fn publisher(&self) -> impl Fn(Arc<Moment>) + Send + use<> {
        let shared = Arc::clone(&self.shared);
        move |moment| {
            let mut desk = shared.desk();
            if desk.moment.as_ref().is_some_and(|old| old.id() == moment.id()) {
                return;
            }
            desk.moment = Some(moment);
            // A picture of an earlier moment stays as it is.
            if desk.view.moment.is_none() {
                desk.has_news = true;
                drop(desk);
                shared.changed.notify_all();
            }
        }
    }

    /// Changes what the user sees. A view that is the same draws nothing again.
    pub fn look(&self, change: impl FnOnce(&mut View)) {
        let mut desk = self.shared.desk();
        let before = desk.view.clone();
        change(&mut desk.view);
        if !desk.view.is_same(&before) {
            desk.has_news = true;
            drop(desk);
            self.shared.changed.notify_all();
        }
    }

    /// The newest picture, or why there is none. Once it is taken, the next one is begun.
    #[must_use]
    pub fn take(&self) -> Option<Result<Picture, RenderError>> {
        let picture = self.shared.desk().picture.take();
        self.shared.changed.notify_all();
        picture
    }
}

impl Drop for Drawing {
    fn drop(&mut self) {
        self.shared.desk().is_closed = true;
        self.shared.changed.notify_all();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// Moves a world to a moment. Keeps its memory.
struct Mover {
    state: State<f64>,
    reader: Reader,
}

impl Mover {
    fn new(moment: &Moment) -> Result<Self, SessionError> {
        Ok(Self { state: State::new(moment.model()), reader: Reader::new(moment)? })
    }

    fn go(&mut self, world: &mut World, moment: &Moment) -> Result<(), RenderError> {
        if !Arc::ptr_eq(world.model(), moment.model()) {
            world.set_model(Arc::clone(moment.model()))?;
        }
        let read = self.reader.state(moment, &mut self.state);
        read.map_err(|error| RenderError::State(error.to_string()))?;
        world.update(&self.state)
    }
}

/// Where the places of the bodies come from.
enum Motion {
    /// From a moment, with what is drawn for it.
    Simulated(Box<Mover>, Scales),
    /// From the [`Still`] of the view.
    Still(Box<State<f64>>),
}

/// Everything that is needed for a picture. Keeps its memory.
struct Artist {
    driver: Driver,
    /// None until there is something to draw, and after the card was lost.
    renderer: Option<Renderer>,
    world: World,
    motion: Motion,
    overlay: Overlay,
}

impl Artist {
    fn new(world: World, motion: Motion, driver: Driver) -> Self {
        Self { driver, renderer: None, world, motion, overlay: Overlay::new() }
    }

    fn picture(
        &mut self,
        view: &View,
        moment: Option<Arc<Moment>>,
    ) -> Result<Picture, RenderError> {
        let Self { world, motion, overlay, .. } = self;
        match (motion, &moment, &view.still) {
            (Motion::Simulated(mover, scales), Some(moment), _) => {
                mover.go(world, moment)?;
                // From the same moment as the picture, not from what the program knew before.
                let show =
                    marks::Show { marks: view.marks, chosen: view.chosen, trail: &view.trail };
                show.fill(overlay, scales, &mut mover.reader, moment)
                    .map_err(|error| RenderError::State(error.to_string()))?;
            }
            (Motion::Still(state), _, Some(still)) => {
                let Frame { position, rotation } = still.pose;
                let attitude = Quat::from_matrix(rotation).normalized().to_array();
                let pose = position.to_array().into_iter().chain(attitude);
                for (own, new) in state.positions.iter_mut().zip(pose) {
                    *own = new;
                }
                world.update(state)?;
                overlay.clone_from(&still.overlay);
            }
            _ => overlay.clear(),
        }
        let renderer = match &mut self.renderer {
            Some(renderer) => renderer,
            None => self.renderer.insert(Renderer::new(Gpu::open(self.driver)?)?),
        };
        let followed = view.orbit.follows.and_then(|body| world.body(body));
        let camera = view.orbit.camera(followed.map(|pose| pose.position));
        let mut image = Image::default();
        renderer.draw(world, &camera, overlay, view.size, view.order, &mut image)?;
        Ok(Picture { image, moment, camera })
    }
}

fn draw(shared: &Shared, mut artist: Artist, mut view: View, tell: &dyn Fn()) {
    loop {
        let waits = |desk: &mut Desk| {
            let is_empty = desk.view.size.contains(&0);
            !desk.is_closed && (desk.picture.is_some() || !desk.has_news || is_empty)
        };
        let desk = shared.changed.wait_while(shared.desk(), waits);
        let mut desk = desk.unwrap_or_else(PoisonError::into_inner);
        if desk.is_closed {
            return;
        }
        view.clone_from(&desk.view);
        let moment = view.moment.clone().or_else(|| desk.moment.clone());
        desk.has_news = false;
        drop(desk);

        let result = artist.picture(&view, moment);
        let is_lost = matches!(result, Err(RenderError::DeviceLost(_) | RenderError::NoDevice(_)));
        let mut desk = shared.desk();
        desk.picture = Some(result);
        desk.has_news |= is_lost;
        drop(desk);
        tell();
        if is_lost {
            artist.renderer = None;
            let closed = |desk: &mut Desk| !desk.is_closed;
            drop(shared.changed.wait_timeout_while(shared.desk(), RETRY, closed));
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::mpsc::{Receiver, channel};

    use rustaerial_session::{Change, LoadRequest};

    use super::*;

    const LONG: Duration = Duration::from_secs(20);

    fn example() -> Session {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
        Session::load(&LoadRequest::file(path)).unwrap()
    }

    fn start(session: &Session) -> (Drawing, Receiver<()>) {
        let (sender, told) = channel();
        let tell = move || {
            let _ = sender.send(());
        };
        (Drawing::start(session, Driver::Best, tell).unwrap(), told)
    }

    #[test]
    fn the_newest_moment_is_drawn_when_the_last_picture_was_taken() {
        if !rustaerial_render::can_test() {
            return;
        }
        let mut session = example();
        let (drawing, told) = start(&session);
        let publish = drawing.publisher();
        let publish = |session: &Session| publish(Arc::new(session.moment()));
        let next = || {
            told.recv_timeout(LONG).unwrap();
            drawing.take().unwrap().unwrap()
        };
        let time = |picture: &Picture| picture.moment.as_ref().unwrap().time();
        let id = |picture: &Picture| picture.moment.as_ref().unwrap().id();
        drawing.look(|view| view.size = [64, 48]);
        let first = next();
        assert_eq!((first.image.width(), first.image.height(), time(&first)), (64, 48, 0.0));

        // One picture is drawn, which nobody takes.
        session.step(100).unwrap();
        publish(&session);
        told.recv_timeout(LONG).unwrap();
        for _ in 0..10 {
            session.step(1).unwrap();
            publish(&session);
        }
        assert!(told.recv_timeout(Duration::from_millis(100)).is_err());
        assert_eq!(time(&drawing.take().unwrap().unwrap()), 0.2);
        // Those in between are left out.
        let last = next();
        assert_eq!(time(&last), session.time());

        // Another view shows the same moment, and the same view is not drawn again.
        drawing.look(|view| view.size = [32, 32]);
        let small = next();
        assert_eq!((small.image.width(), id(&small)), (32, id(&last)));
        drawing.look(|view| view.size = [32, 32]);
        assert!(told.recv_timeout(Duration::from_millis(100)).is_err());
        drawing.look(|view| view.size = [64, 48]);
        assert_eq!(next().image, last.image);

        // An earlier moment stays, whatever the simulation does.
        let earlier = first.moment.clone();
        drawing.look(|view| view.moment = earlier);
        assert_eq!(next().image, first.image);
        session.step(100).unwrap();
        publish(&session);
        assert!(told.recv_timeout(Duration::from_millis(100)).is_err());
        drawing.look(|view| view.moment = None);
        assert_eq!(time(&next()), session.time());
    }

    #[test]
    fn the_camera_follows_a_body_in_the_moment_that_it_shows() {
        if !rustaerial_render::can_test() {
            return;
        }
        let mut session = example();
        let (drawing, told) = start(&session);
        drawing.look(|view| {
            view.size = [64, 48];
            let body = Vec3::new(0.0, 0.0, 1.0);
            view.orbit.follow(None, Some((1, body)));
        });
        told.recv_timeout(LONG).unwrap();
        let before = drawing.take().unwrap().unwrap().camera;
        session.change(&[Change::new("body/chassis/position/x", 3.0)]).unwrap();
        drawing.publisher()(Arc::new(session.moment()));
        told.recv_timeout(LONG).unwrap();
        let after = drawing.take().unwrap().unwrap().camera;
        let moved = after.position - before.position;
        assert!((moved - Vec3::new(3.0, 0.0, 0.0)).norm() < 1e-9, "{moved:?}");
        assert_eq!(after.attitude, before.attitude);
    }

    #[test]
    fn a_changed_model_is_taken_over() {
        if !rustaerial_render::can_test() {
            return;
        }
        let mut session = example();
        let (drawing, told) = start(&session);
        session.change(&[Change::new("body/chassis/mass", 2.0)]).unwrap();
        drawing.publisher()(Arc::new(session.moment()));
        drawing.look(|view| view.size = [16, 16]);
        told.recv_timeout(LONG).unwrap();
        assert!(drawing.take().unwrap().is_ok());
    }

    #[test]
    fn a_missing_card_is_an_error_and_not_the_end() {
        if !rustaerial_render::can_test() {
            return;
        }
        let session = example();
        let (drawing, _) = start(&session);
        drawing.look(|view| view.size = [16, 16]);
        let view = drawing.shared.desk().view.clone();
        let moment = Arc::new(session.moment());
        let mut world = World::new(Arc::clone(session.model()), session.scene()).unwrap();
        let mut mover = Mover::new(&moment).unwrap();
        mover.go(&mut world, &moment).unwrap();
        // macOS has no software driver, which is as good as no card.
        let motion = Motion::Simulated(Box::new(mover), *drawing.scales().unwrap());
        let mut artist = Artist::new(world, motion, Driver::Software);
        let result = artist.picture(&view, Some(Arc::clone(&moment)));
        if cfg!(target_os = "macos") {
            assert!(matches!(result, Err(RenderError::NoDevice(_))), "{result:?}");
        }
        artist.driver = Driver::Best;
        assert!(artist.picture(&view, Some(moment)).is_ok());
    }
}

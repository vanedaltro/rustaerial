//! The window: a tree of the parts, the 3D view with its time bar, plots, and a list of values.
//!
//! Everything can be done with keys, too. F1 shows them.

mod controls;
mod help;
mod import;
mod opening;
mod parts;
mod plots;
mod theme;
mod values;
mod view;

use std::sync::Arc;
use std::time::{Duration, Instant};

use futures::StreamExt as _;
use futures::channel::mpsc::{Sender, channel};
use gpui::prelude::*;
use gpui::{
    App, Bounds, Context, Entity, ExternalPaths, FocusHandle, MouseButton, MouseMoveEvent, Pixels,
    Subscription, UniformListScrollHandle, WeakEntity, Window, div, px,
};
use gpui_component::input::InputState;
use gpui_component::resizable::{h_resizable, resizable_panel, v_resizable};
use gpui_component::tree::TreeState;
use gpui_component::{ActiveTheme as _, StyledExt as _};

use crate::window::import::Forms;
use crate::window::view::{Drag, Seen};
use crate::{Document, Gamepads, Hands, Importing, PadButton, Sticks};

/// So often the hands are looked at while somebody flies.
const HANDS: Duration = Duration::from_millis(10);

/// Everything that the window shows.
pub struct Studio {
    document: Option<Document>,
    /// An import, in front of the document.
    importing: Option<Importing>,
    forms: Forms,
    /// The name of the file that is being opened.
    opening: Option<String>,
    /// Why a file could not be opened: its name, and what is wrong.
    refused: Option<(String, String)>,
    /// Counts what was opened, so that only the last one is shown.
    attempt: usize,
    /// Tells this window about something new. It can be used from every thread.
    news: Sender<()>,

    seen: Option<Seen>,
    /// Where the picture, the time bar and the plots are in the window.
    place: Bounds<Pixels>,
    track: Bounds<Pixels>,
    plot_place: Bounds<Pixels>,
    /// Why there is no new picture.
    no_picture: Option<String>,
    drag: Option<Drag>,
    drawn: Instant,

    /// Listens only once somebody wants to fly.
    gamepads: Option<Gamepads>,
    hands: Hands,
    sticks: Sticks,

    tree: Entity<TreeState>,
    /// The part that the tree shows as chosen.
    planted: Option<usize>,
    search: Entity<InputState>,
    typed: Entity<InputState>,
    /// The values that were found, and which of them is chosen.
    found: Vec<usize>,
    values_scroll: UniformListScrollHandle,
    value: Option<usize>,
    /// For what they were found: the chosen part, the text, and whether it is a recording.
    found_for: Option<(Option<usize>, String, bool)>,
    /// The time under the pointer in a plot.
    pointed: Option<f64>,

    has_help: bool,
    /// Whether the user chose light or dark. Otherwise it is as in the system.
    has_own_theme: bool,
    tree_focus: FocusHandle,
    view_focus: FocusHandle,
    time_focus: FocusHandle,
    values_focus: FocusHandle,
    /// They end with this.
    _subscriptions: Vec<Subscription>,
}

impl std::fmt::Debug for Studio {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Studio").field("document", &self.document).finish_non_exhaustive()
    }
}

/// Prepares the look and the keys. Call it once, before the window is opened.
pub fn init(cx: &mut App) {
    gpui_component::init(cx);
    help::bind_keys(cx);
    theme::init(cx);
}

impl Studio {
    /// An empty window.
    pub fn new(window: &mut Window, cx: &mut Context<Self>) -> Self {
        let (news, mut told) = channel(1);
        cx.spawn(async move |this: WeakEntity<Self>, cx| {
            while told.next().await.is_some() {
                // It only asks for a new frame. That takes what is new, at the pace of the
                // display, and not at all while the window is hidden.
                if this.update(cx, |_, cx| cx.notify()).is_err() {
                    return;
                }
            }
        })
        .detach();
        cx.spawn_in(window, async move |this, cx| {
            loop {
                let flies = this.update_in(cx, |this, _, cx| this.look_at_hands(cx));
                let Ok(flies) = flies else { return };
                let pause = if flies { HANDS } else { HANDS * 10 };
                cx.background_executor().timer(pause).await;
            }
        })
        .detach();
        let tree = cx.new(|cx| TreeState::new(cx));
        let search = cx.new(|cx| InputState::new(window, cx).placeholder("Search all values"));
        let typed = cx.new(|cx| InputState::new(window, cx).placeholder("New value"));
        let view_focus = cx.focus_handle().tab_stop(true);
        let tree_focus = cx.focus_handle().tab_stop(true);
        let subscriptions = vec![
            cx.on_focus(&tree_focus, window, |this, window, cx| {
                this.tree.update(cx, |tree, cx| tree.focus(window, cx));
            }),
            cx.observe(&tree, |this, _, cx| this.tree_changed(cx)),
            cx.subscribe_in(&search, window, Self::search_changed),
            cx.subscribe_in(&typed, window, Self::value_typed),
            // Nobody hears any more that a key goes up.
            cx.on_blur(&view_focus, window, |this, _, _| this.hands.release_all()),
            // For example a button that is gone after a click. The keys go on.
            cx.on_focus_lost(window, |this, window, cx| this.view_focus.focus(window, cx)),
            cx.observe_window_activation(window, |this, _, _| this.hands.release_all()),
            cx.observe_window_appearance(window, Self::system_theme_changed),
        ];
        // The system ends the program without dropping anything, but a recording needs its end.
        cx.on_app_quit(|this, _| {
            this.importing = None;
            this.document = None;
            async {}
        })
        .detach();
        view_focus.focus(window, cx);
        Self {
            document: None,
            importing: None,
            forms: Forms::new(cx),
            opening: None,
            refused: None,
            attempt: 0,
            news,
            seen: None,
            place: Bounds::default(),
            track: Bounds::default(),
            plot_place: Bounds::default(),
            no_picture: None,
            drag: None,
            drawn: Instant::now(),
            gamepads: None,
            hands: Hands::default(),
            sticks: Sticks::default(),
            tree,
            planted: None,
            search,
            typed,
            found: Vec::new(),
            values_scroll: UniformListScrollHandle::new(),
            value: None,
            found_for: None,
            pointed: None,
            has_help: false,
            has_own_theme: false,
            tree_focus,
            view_focus,
            time_focus: cx.focus_handle().tab_stop(true),
            values_focus: cx.focus_handle().tab_stop(true),
            _subscriptions: subscriptions,
        }
    }

    /// The model that is open.
    #[must_use]
    pub fn document(&self) -> Option<&Document> {
        self.document.as_ref()
    }

    /// The same, to do something with it.
    pub fn document_mut(&mut self) -> Option<&mut Document> {
        self.document.as_mut()
    }

    /// Takes these gamepads from now on, instead of those of the machine.
    pub fn use_gamepads(&mut self, gamepads: Gamepads) {
        self.gamepads = Some(gamepads);
    }

    /// What went wrong, for people, if something did: with a file, with the pictures, or in the
    /// simulation.
    #[must_use]
    pub fn problem(&self) -> Option<&str> {
        let refused = self.refused.as_ref().map(|(_, problem)| problem.as_str());
        let import = self.importing.as_ref().and_then(Importing::problem);
        let document = self.active().and_then(Document::problem);
        refused.or(import).or(self.no_picture.as_deref()).or(document)
    }

    /// Where the 3D view is in the window: left, top, width and height in points.
    #[must_use]
    pub fn picture_place(&self) -> [u32; 4] {
        numbers(self.place)
    }

    /// The same for the time bar.
    #[must_use]
    pub fn time_place(&self) -> [u32; 4] {
        numbers(self.track)
    }

    /// The same for the lines of the last plot.
    #[must_use]
    pub fn plot_place(&self) -> [u32; 4] {
        numbers(self.plot_place)
    }

    /// Passes on what the keys and the gamepad want, if somebody flies.
    fn look_at_hands(&mut self, cx: &mut Context<Self>) -> bool {
        let Some(document) = self.document.as_mut().filter(|_| self.importing.is_none()) else {
            return false;
        };
        let Some(level) = document.level() else {
            self.sticks = Sticks::default();
            return false;
        };
        let gamepads = self.gamepads.as_ref();
        for button in gamepads.into_iter().flat_map(Gamepads::buttons) {
            match button {
                PadButton::Run => document.run_or_pause(),
                PadButton::Reset => document.reset(),
                PadButton::NextLevel => document.fly(level.next()),
            }
            cx.notify();
        }
        let pad = gamepads.and_then(Gamepads::pad).map(|pad| pad.sticks);
        let sticks = self.hands.go_on(HANDS, pad);
        // A speed turns with the vehicle, so it is told again and again. While it waits,
        // nothing changes.
        if sticks != self.sticks || document.is_running() {
            document.steer(sticks);
        }
        if sticks != self.sticks {
            self.sticks = sticks;
            cx.notify();
        }
        true
    }

    /// Takes over what is new, once for every frame.
    fn refresh(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        // After a pause of the machine, a recording does not jump.
        let time = self.drawn.elapsed().as_secs_f64().min(0.1);
        self.drawn = Instant::now();
        if self.refresh_import(window, cx) {
            return;
        }
        let Some(document) = &mut self.document else { return };
        document.update(time);
        if document.is_running() {
            // Plots also go on when there are no pictures.
            window.request_animation_frame();
        }
        self.take_picture(window);
        self.show_choice(cx);
        self.find_values(cx);
    }

    fn body(&mut self, window: &mut Window, cx: &mut Context<Self>) -> gpui::AnyElement {
        if self.importing.is_some() {
            return h_resizable("import-columns")
                .child(
                    resizable_panel()
                        .size(px(240.0))
                        .size_range(px(140.0)..px(500.0))
                        .child(self.import_parts(window, cx)),
                )
                .child(resizable_panel().child(self.view(window, cx)))
                .child(
                    resizable_panel()
                        .size(px(400.0))
                        .size_range(px(360.0)..px(700.0))
                        .child(self.import_steps(cx)),
                )
                .into_any_element();
        }
        if self.document.is_none() {
            return self.empty(cx).into_any_element();
        }
        let has_plots = self.document.as_ref().is_some_and(|open| !open.plots.list.is_empty());
        let middle = v_resizable("middle")
            .child(resizable_panel().child(self.view_with_time(window, cx)))
            .child(
                resizable_panel()
                    .visible(has_plots)
                    .size(px(230.0))
                    .size_range(px(110.0)..px(900.0))
                    .child(self.plots(window, cx)),
            );
        h_resizable("columns")
            .child(
                resizable_panel()
                    .size(px(220.0))
                    .size_range(px(140.0)..px(500.0))
                    .child(self.parts(window, cx)),
            )
            .child(resizable_panel().child(middle))
            .child(
                resizable_panel()
                    .size(px(330.0))
                    .size_range(px(240.0)..px(700.0))
                    .child(self.values(window, cx)),
            )
            .into_any_element()
    }
}

impl Render for Studio {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        self.refresh(window, cx);
        let root = div()
            .key_context("Studio")
            .id("studio")
            .size_full()
            .v_flex()
            .bg(cx.theme().background)
            .text_color(cx.theme().foreground)
            .text_sm()
            // A drag goes on where the pointer leaves the place in which it began.
            .on_mouse_move(
                cx.listener(|this, event: &MouseMoveEvent, _, cx| this.dragged(event, cx)),
            )
            .on_mouse_up(MouseButton::Left, cx.listener(Self::let_go))
            .on_mouse_up(MouseButton::Right, cx.listener(Self::let_go))
            .on_mouse_up(MouseButton::Middle, cx.listener(Self::let_go))
            .drag_over::<ExternalPaths>(|style, _, _, cx| style.bg(cx.theme().drop_target))
            .on_drop(cx.listener(|this, paths: &ExternalPaths, window, cx| {
                this.open_paths(paths.paths(), window, cx);
            }));
        Self::listen(root, cx)
            .child(self.toolbar(cx))
            .children(self.messages(cx))
            .child(div().flex_1().min_h_0().child(self.body(window, cx)))
            .when(self.has_help, |root| root.child(Self::help(window, cx)))
    }
}

/// A new picture or something else to show, from any thread.
fn teller(news: &Sender<()>) -> impl Fn() + Clone + Send + 'static + use<> {
    let news = Arc::new(news.clone());
    move || {
        // If it is full, the window has not looked since the last time, and will.
        let _ = Sender::clone(&news).try_send(());
    }
}

fn numbers(place: Bounds<Pixels>) -> [u32; 4] {
    let Bounds { origin, size } = place;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a place")]
    [origin.x, origin.y, size.width, size.height].map(|length| f32::from(length).round() as u32)
}

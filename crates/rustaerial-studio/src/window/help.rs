//! The keys, and the page that shows them.

use gpui::prelude::*;
use gpui::{App, Context, Div, KeyBinding, SharedString, Stateful, Window, actions, div, px};
use gpui_component::button::Button;
use gpui_component::kbd::Kbd;
use gpui_component::{ActiveTheme as _, StyledExt as _};

use super::Studio;
use crate::FlightKey;

actions!(
    studio,
    [
        /// Asks for files to open.
        Open,
        /// Runs or pauses.
        Run,
        /// Makes one step.
        Step,
        /// Goes back to the start.
        Reset,
        /// Runs twice as fast.
        Faster,
        /// Runs half as fast.
        Slower,
        /// Shows the moment before.
        Back,
        /// Shows the moment after.
        Forward,
        /// Shows the first moment.
        ToStart,
        /// Shows the present.
        ToNow,
        /// Begins or ends to fly by hand.
        Fly,
        /// Flies at the next level.
        NextLevel,
        /// Follows the chosen body, or not any more.
        Follow,
        /// Sees everything.
        SeeAll,
        /// Goes nearer.
        Nearer,
        /// Goes away.
        Farther,
        /// Writes a recording, or finishes it.
        Record,
        /// Goes to the search field.
        Find,
        /// Goes to the 3D view.
        GoToView,
        /// Changes between light and dark.
        ChangeTheme,
        /// Shows the keys, or hides them.
        Help,
        /// Closes the help or forgets what is chosen.
        Dismiss,
        /// Goes from the tree to what comes after it.
        LeaveTree,
        /// Goes from the tree to what comes before it.
        LeaveTreeBack,
        /// Ends the app.
        Quit,
    ]
);

/// A key with the one that people use for commands on their system.
macro_rules! command {
    ($key:literal) => {
        if cfg!(target_os = "macos") { concat!("cmd-", $key) } else { concat!("ctrl-", $key) }
    };
}

/// Where the short keys count: everywhere but where text is typed or a list has the keys.
const PLAIN: &str = "View || TimeBar";
const EVERYWHERE: &str = "Studio";

pub(super) fn bind_keys(cx: &mut App) {
    cx.bind_keys([
        KeyBinding::new(command!("o"), Open, Some(EVERYWHERE)),
        KeyBinding::new("space", Run, Some(PLAIN)),
        KeyBinding::new("f5", Run, Some(EVERYWHERE)),
        KeyBinding::new(".", Step, Some(PLAIN)),
        KeyBinding::new("f10", Step, Some(EVERYWHERE)),
        KeyBinding::new("backspace", Reset, Some(PLAIN)),
        KeyBinding::new("shift-f5", Reset, Some(EVERYWHERE)),
        KeyBinding::new("pageup", Faster, Some(PLAIN)),
        KeyBinding::new("pagedown", Slower, Some(PLAIN)),
        KeyBinding::new("[", Back, Some(PLAIN)),
        KeyBinding::new("]", Forward, Some(PLAIN)),
        KeyBinding::new("left", Back, Some("TimeBar")),
        KeyBinding::new("right", Forward, Some("TimeBar")),
        KeyBinding::new("home", ToStart, Some(PLAIN)),
        KeyBinding::new("end", ToNow, Some(PLAIN)),
        KeyBinding::new("f", Follow, Some(PLAIN)),
        KeyBinding::new("0", SeeAll, Some(PLAIN)),
        KeyBinding::new("=", Nearer, Some(PLAIN)),
        KeyBinding::new("+", Nearer, Some(PLAIN)),
        KeyBinding::new("-", Farther, Some(PLAIN)),
        KeyBinding::new("t", Fly, Some(PLAIN)),
        KeyBinding::new("g", NextLevel, Some(PLAIN)),
        KeyBinding::new(command!("r"), Record, Some(EVERYWHERE)),
        KeyBinding::new(command!("f"), Find, Some(EVERYWHERE)),
        KeyBinding::new(command!("e"), GoToView, Some(EVERYWHERE)),
        KeyBinding::new(command!("t"), ChangeTheme, Some(EVERYWHERE)),
        KeyBinding::new("tab", LeaveTree, Some("Parts")),
        KeyBinding::new("shift-tab", LeaveTreeBack, Some("Parts")),
        KeyBinding::new("f1", Help, Some(EVERYWHERE)),
        KeyBinding::new("escape", Dismiss, Some(EVERYWHERE)),
        KeyBinding::new(command!("q"), Quit, None),
    ]);
    cx.on_action(super::opening::quit);
}

/// Keys as GPUI calls them, and what they do.
type Line = (&'static [&'static str], &'static str);

/// The help, in parts with a title.
const HELP: [(&str, &[Line]); 4] = [
    (
        "Run",
        &[
            (&["space"], "Run or pause"),
            (&["."], "One step"),
            (&["backspace"], "Reset"),
            (&["pageup", "pagedown"], "Faster, slower"),
            (&["[", "]"], "Moment before, after"),
            (&["home", "end"], "Start, present"),
            (&[command!("r")], "Record into a file"),
        ],
    ),
    (
        "Look",
        &[
            (&["up", "down", "left", "right"], "Turn the camera"),
            (&["shift-up", "shift-left"], "Move the camera"),
            (&["=", "-"], "Nearer, farther"),
            (&["f"], "Follow what is chosen"),
            (&["0"], "See everything"),
            (&["1", "8"], "First to last of the menu Show"),
        ],
    ),
    (
        "Window",
        &[
            (&[command!("o")], "Open files"),
            (&[command!("f")], "Search values"),
            (&[command!("e")], "Back to the 3D view"),
            (&["tab"], "Next button or list"),
            (&["space", "enter"], "Plot, change a value in the list"),
            (&[command!("t")], "Light or dark"),
            (&["f1"], "This help"),
        ],
    ),
    ("Fly", &[(&["t"], "Fly, or let go"), (&["g"], "Next level: speed, tilt, turn rates")]),
];

/// The picture of a key.
pub(super) fn key(name: &'static str) -> Option<Kbd> {
    gpui::Keystroke::parse(name).ok().map(Kbd::new)
}

fn line(keys: &[&'static str], what: impl Into<SharedString>) -> Div {
    div()
        .h_flex()
        .gap_3()
        .child(
            div()
                .w(px(135.0))
                .flex_none()
                .h_flex()
                .gap_1()
                .children(keys.iter().filter_map(|name| key(name))),
        )
        .child(what.into())
}

fn part(title: &'static str, lines: impl IntoIterator<Item = Div>) -> Div {
    div().v_flex().gap_1p5().w(px(370.0)).child(div().font_semibold().child(title)).children(lines)
}

impl Studio {
    /// Connects all actions.
    pub(super) fn listen(root: Stateful<Div>, cx: &mut Context<Self>) -> Stateful<Div> {
        /// Something to do with the open model.
        macro_rules! with {
            ($root:expr, $($action:ty => $what:expr),+ $(,)?) => {
                $root$(.on_action(cx.listener(|this, _: &$action, _, cx| {
                    if let Some(document) = &mut this.document {
                        let what: fn(&mut crate::Document) = $what;
                        what(document);
                        cx.notify();
                    }
                })))+
            };
        }
        let root = with!(root,
            Run => crate::Document::run_or_pause,
            Step => crate::Document::step,
            Reset => crate::Document::reset,
            Faster => |document| document.set_speed((document.speed() * 2.0).min(16.0)),
            Slower => |document| document.set_speed((document.speed() / 2.0).max(1.0 / 64.0)),
            Back => |document| document.timeline_mut().go(-1),
            Forward => |document| document.timeline_mut().go(1),
            ToStart => |document| document.timeline_mut().look_at_share(0.0),
            ToNow => |document| document.timeline_mut().go_live(),
            Follow => crate::Document::follow_chosen,
            SeeAll => crate::Document::see_all,
            Nearer => |document| document.orbit_mut().zoom(0.8),
            Farther => |document| document.orbit_mut().zoom(1.25),
        );
        root.on_action(cx.listener(|_, _: &Open, window, cx| Self::choose_files(window, cx)))
            .on_action(cx.listener(|this, _: &Fly, window, cx| this.fly_or_not(window, cx)))
            .on_action(cx.listener(|this, _: &NextLevel, window, cx| this.next_level(window, cx)))
            .on_action(cx.listener(|this, _: &Record, window, cx| {
                this.record_or_finish(window, cx);
            }))
            .on_action(cx.listener(|this, _: &Find, window, cx| {
                if this.document.is_some() {
                    this.search.update(cx, |search, cx| search.focus(window, cx));
                }
            }))
            .on_action(cx.listener(|this, _: &GoToView, window, cx| {
                this.view_focus.focus(window, cx);
            }))
            .on_action(cx.listener(|this, _: &ChangeTheme, window, cx| {
                this.change_theme(window, cx);
            }))
            .on_action(cx.listener(|this, _: &Help, _, cx| {
                this.has_help = !this.has_help;
                cx.notify();
            }))
            .on_action(cx.listener(|this, _: &Dismiss, window, cx| {
                if this.has_help {
                    this.has_help = false;
                } else if this.view_focus.is_focused(window) {
                    this.choose(None, cx);
                } else {
                    this.view_focus.focus(window, cx);
                }
                cx.notify();
            }))
    }

    /// The page with all keys.
    pub(super) fn help(window: &Window, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let theme = cx.theme();
        let [run, look, app, (fly, more)] =
            HELP.map(|(title, lines)| (title, lines.iter().map(|(keys, what)| line(keys, *what))));
        // Opposites share a line.
        let flight = FlightKey::ALL.as_chunks::<2>().0.iter().map(|pair| {
            let what = format!("{}, {}", pair[0].2, pair[1].2.to_lowercase());
            line(&[pair[0].1, pair[1].1], what)
        });
        let pad = "Gamepad: left stick climbs and turns, right stick goes forward and sideways. \
                   Start runs or pauses, Select resets, the upper button takes the next level.";
        let mouse = "Mouse: drag to turn, right button or shift to move, wheel to zoom. Click a \
                     body to choose it, twice to follow it.";
        let muted = theme.muted_foreground;
        let page = div()
            .id("help")
            .occlude()
            .max_h(window.viewport_size().height - px(80.0))
            .overflow_y_scroll()
            .p_6()
            .v_flex()
            .gap_5()
            .bg(theme.popover)
            .text_color(theme.popover_foreground)
            .border_1()
            .border_color(theme.border)
            .rounded(theme.radius_lg)
            .shadow_lg()
            .child(
                div()
                    .h_flex()
                    .justify_between()
                    .child(div().text_lg().font_semibold().child("Keys"))
                    .child(Button::new("close-help").label("Close").on_click(cx.listener(
                        |this, _, _, cx| {
                            this.has_help = false;
                            cx.notify();
                        },
                    ))),
            )
            .child(
                div()
                    .flex()
                    .gap_6()
                    .child(
                        div()
                            .v_flex()
                            .gap_5()
                            .child(part(run.0, run.1))
                            .child(part(look.0, look.1)),
                    )
                    .child(
                        div()
                            .v_flex()
                            .gap_5()
                            .child(part(fly, more.chain(flight)))
                            .child(part(app.0, app.1)),
                    ),
            )
            .child(div().w(px(760.0)).v_flex().gap_1().text_color(muted).child(mouse).child(pad));
        div()
            .absolute()
            .size_full()
            .occlude()
            .flex()
            .items_center()
            .justify_center()
            .bg(theme.overlay)
            .child(page)
    }
}

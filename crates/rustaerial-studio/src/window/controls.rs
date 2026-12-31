//! The row of buttons, messages, and the time bar.

use gpui::prelude::*;
use gpui::{Context, MouseButton, MouseDownEvent, SharedString, Window, canvas, div, px, relative};
use gpui_component::alert::Alert;
use gpui_component::button::{Button, ButtonVariants as _};
use gpui_component::menu::{DropdownMenu as _, PopupMenuItem};
use gpui_component::{ActiveTheme as _, Disableable as _, IconName, StyledExt as _};

use super::Studio;
use super::help::{ChangeTheme, Fly, Help, Open, Record, Reset, Run, Step};
use super::view::Drag;
use crate::{Gamepads, Level, Mark, Marks};

/// How fast a run can be chosen to go, in simulated seconds for each real one.
const SPEEDS: [f64; 8] = [0.1, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0];

fn speed_text(speed: f64) -> SharedString {
    let mut text = format!("{speed:.3}");
    while text.ends_with('0') {
        text.pop();
    }
    format!("{}x", text.trim_end_matches('.')).into()
}

impl Studio {
    /// Begins to fly, or lets go.
    pub(super) fn fly_or_not(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let level = self.active().and_then(crate::Document::level);
        if level.is_some() {
            if let Some(document) = &mut self.document {
                document.stop_flying();
            }
            cx.notify();
        } else {
            self.fly(Level::Velocity, window, cx);
        }
    }

    pub(super) fn next_level(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let level = self.active().and_then(crate::Document::level);
        self.fly(level.map_or(Level::Velocity, Level::next), window, cx);
    }

    /// Flies the chosen vehicle, or the first one, with keys and gamepads.
    pub fn fly(&mut self, level: Level, window: &mut Window, cx: &mut Context<Self>) {
        let Some(document) = self.document.as_mut().filter(|_| self.importing.is_none()) else {
            return;
        };
        if self.gamepads.is_none() {
            // Without them there are still the keys.
            self.gamepads = Gamepads::listen().ok();
        }
        document.fly(level);
        // The keys fly only while the view has them.
        self.view_focus.focus(window, cx);
        cx.notify();
    }

    /// The choice of how fast it runs.
    fn speeds(speed: f64, has_model: bool, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let this = cx.entity().downgrade();
        Button::new("speed")
            .label(speed_text(speed))
            .ghost()
            .dropdown_caret(true)
            .disabled(!has_model)
            .tooltip("Simulated seconds in each second")
            .dropdown_menu(move |menu, _, _| {
                SPEEDS.iter().fold(menu, |menu, choice| {
                    let (this, choice) = (this.clone(), *choice);
                    let item = PopupMenuItem::new(speed_text(choice)).checked(choice == speed);
                    menu.item(item.on_click(move |_, _, cx| {
                        let _ = this.update(cx, |this, cx| {
                            if let Some(document) = &mut this.document {
                                document.set_speed(choice);
                            }
                            cx.notify();
                        });
                    }))
                })
            })
    }

    /// The choice of what is shown on top of the 3D view.
    fn marks(
        document: Option<&crate::Document>,
        cx: &mut Context<Self>,
    ) -> impl IntoElement + use<> {
        let this = cx.entity().downgrade();
        let marks = document.map_or_else(Marks::default, |document| document.marks);
        let is_replay = document.is_some_and(|document| document.recording_name().is_some());
        Button::new("marks")
            .label("Show")
            .ghost()
            .dropdown_caret(true)
            .disabled(document.is_none())
            .tooltip("Forces, wind, contacts, trails and more")
            .dropdown_menu(move |menu, _, _| {
                Mark::ALL.iter().zip(1..).fold(menu, |menu, (mark, key)| {
                    let (this, mark) = (this.clone(), *mark);
                    // Forces follow from more than a recording has.
                    let is_missing = is_replay && mark.needs_state();
                    let note = if is_missing { " (not in a recording)" } else { "" };
                    let item = PopupMenuItem::new(format!("{key}  {}{note}", mark.title()));
                    let item = item.checked(marks.has(mark)).disabled(is_missing);
                    menu.item(item.on_click(move |_, _, cx| {
                        let _ = this.update(cx, |this, cx| this.show_or_hide(mark, cx));
                    }))
                })
            })
    }

    /// Shows something on top of the 3D view, or not any more.
    pub(super) fn show_or_hide(&mut self, mark: Mark, cx: &mut Context<Self>) {
        if let Some(document) = self.active_mut() {
            document.marks.toggle(mark);
        }
        cx.notify();
    }

    /// The choice of what the sticks give.
    fn levels(level: Option<Level>, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let this = cx.entity().downgrade();
        Button::new("level")
            .label(format!("Sticks: {}", level.map_or("", Level::title).to_lowercase()))
            .ghost()
            .dropdown_caret(true)
            .tooltip("What the sticks give")
            .dropdown_menu(move |menu, _, _| {
                Level::ALL.iter().fold(menu, |menu, choice| {
                    let (this, choice) = (this.clone(), *choice);
                    let text = format!("{}: {}", choice.title(), choice.description());
                    let item = PopupMenuItem::new(text).checked(level == Some(choice));
                    menu.item(item.on_click(move |_, window, cx| {
                        let _ = this.update(cx, |this, cx| this.fly(choice, window, cx));
                    }))
                })
            })
    }

    pub(super) fn toolbar(&self, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let document = self.active();
        let has_model = document.is_some();
        let is_running = document.is_some_and(crate::Document::is_running);
        let is_replay = document.is_some_and(|document| document.recording_name().is_some());
        let is_recording = document.is_some_and(crate::Document::is_recording);
        let level = document.and_then(crate::Document::level);
        let speed = document.map_or(1.0, crate::Document::speed);
        let action = |id: &'static str, label: &'static str| Button::new(id).label(label);

        let run = action("run", if is_running { "Pause" } else { "Run" })
            .icon(if is_running { IconName::Pause } else { IconName::Play })
            .primary()
            .w(px(92.0))
            .disabled(!has_model)
            .tooltip_with_action("Run or pause", &Run, Some("View"))
            .on_click(|_, window, cx| window.dispatch_action(Box::new(Run), cx));
        let border = cx.theme().border;
        let line = || div().w(px(1.0)).h(px(20.0)).bg(border);

        div()
            .flex_none()
            .h_flex()
            .gap_2()
            .px_3()
            .py_2()
            .border_b_1()
            .border_color(cx.theme().border)
            .child(
                super::opening::open_button("open")
                    .icon(IconName::FolderOpen)
                    .tooltip_with_action(
                        "Open a model, a recording or a CAD file",
                        &Open,
                        Some("Studio"),
                    )
                    .on_click(cx.listener(|_, _, window, cx| Self::choose_files(window, cx))),
            )
            .child(line())
            .child(run)
            .child(
                action("step", "Step")
                    .disabled(!has_model)
                    .tooltip_with_action("One step, then pause", &Step, Some("View"))
                    .on_click(|_, window, cx| window.dispatch_action(Box::new(Step), cx)),
            )
            .child(
                action("reset", "Reset")
                    .disabled(!has_model)
                    .tooltip_with_action("Back to the start", &Reset, Some("View"))
                    .on_click(|_, window, cx| window.dispatch_action(Box::new(Reset), cx)),
            )
            .child(Self::speeds(speed, has_model, cx))
            .child(line())
            .child(
                action("fly", if level.is_some() { "Let go" } else { "Fly" })
                    .toggled(level.is_some())
                    .disabled(!has_model || is_replay)
                    .tooltip_with_action("Fly with keys or a gamepad", &Fly, Some("View"))
                    .on_click(cx.listener(|this, _, window, cx| this.fly_or_not(window, cx))),
            )
            .when(level.is_some(), |row| row.child(Self::levels(level, cx)))
            .child(line())
            .child(Self::marks(document, cx))
            .child(div().flex_1())
            .child(
                action("record", if is_recording { "Finish recording" } else { "Record" })
                    .toggled(is_recording)
                    .disabled(!has_model || is_replay)
                    .tooltip_with_action("Write the run into a file", &Record, Some("Studio"))
                    .on_click(cx.listener(|this, _, window, cx| {
                        this.record_or_finish(window, cx);
                    })),
            )
            .child(
                Button::new("theme")
                    .ghost()
                    .icon(if cx.theme().is_dark() { IconName::Sun } else { IconName::Moon })
                    .accessibility_label("Light or dark")
                    .tooltip_with_action("Light or dark", &ChangeTheme, Some("Studio"))
                    .on_click(cx.listener(|this, _, window, cx| this.change_theme(window, cx))),
            )
            .child(
                action("help-button", "Keys")
                    .ghost()
                    .tooltip_with_action("All keys", &Help, Some("Studio"))
                    .on_click(|_, window, cx| window.dispatch_action(Box::new(Help), cx)),
            )
    }

    /// What went wrong or should be known, above everything else.
    pub(super) fn messages(&self, cx: &mut Context<Self>) -> Vec<gpui::AnyElement> {
        let mut messages = Vec::new();
        let mut add = |alert: Alert| {
            messages.push(div().flex_none().px_3().pt_2().child(alert).into_any_element());
        };
        if let Some((name, problem)) = &self.refused {
            let title = format!("{name} cannot be opened");
            let close = cx.listener(|this, _: &gpui::ClickEvent, _, cx| {
                this.refused = None;
                cx.notify();
            });
            add(Alert::error("refused", problem.clone()).title(title).on_close(close));
        }
        if (self.document.is_some() || self.importing.is_some())
            && let Some(name) = &self.opening
        {
            add(Alert::info("opening", format!("Opening {name}")));
        }
        if let Some(problem) = &self.no_picture {
            let title = "There is no new picture. The simulation goes on";
            add(Alert::error("no-picture", problem.clone()).title(title));
        }
        if let Some(problem) = self.importing.as_ref().and_then(crate::Importing::problem) {
            let close = cx.listener(|this, _: &gpui::ClickEvent, _, cx| {
                if let Some(importing) = &mut this.importing {
                    importing.dismiss();
                }
                cx.notify();
            });
            add(Alert::error("import-problem", problem.to_owned()).on_close(close));
        }
        let Some(document) = self.active() else { return messages };
        let dismiss = || {
            cx.listener(|this, _: &gpui::ClickEvent, _, cx| {
                if let Some(document) = &mut this.document {
                    document.dismiss();
                }
                cx.notify();
            })
        };
        if let Some(problem) = document.problem() {
            add(Alert::error("problem", problem.to_owned()).on_close(dismiss()));
        } else if let Some(done) = document.done() {
            add(Alert::success("done", done.to_owned()).on_close(dismiss()));
        }
        if let [first, more @ ..] = document.warnings() {
            let more =
                if more.is_empty() { String::new() } else { format!(" (and {} more)", more.len()) };
            let close = cx.listener(|this, _: &gpui::ClickEvent, _, cx| {
                if let Some(document) = &mut this.document {
                    document.forget_warnings();
                }
                cx.notify();
            });
            add(Alert::warning("warnings", format!("{first}{more}")).on_close(close));
        }
        messages
    }

    /// The bar from the start to the present, with the moment that is shown.
    pub(super) fn time_bar(
        &self,
        window: &Window,
        cx: &mut Context<Self>,
    ) -> impl IntoElement + use<> {
        let theme = cx.theme();
        let document = self.document.as_ref();
        let timeline = document.map(crate::Document::timeline);
        let share = timeline.map_or(1.0, crate::Timeline::share);
        let is_live = timeline.is_none_or(crate::Timeline::is_live);
        let is_replay = document.is_some_and(|document| document.recording_name().is_some());
        let end = timeline.map_or(0.0, crate::Timeline::end);
        let time = timeline.map_or(0.0, |timeline| timeline.shown().time());
        let is_focused = self.time_focus.is_focused(window);
        #[allow(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let place = relative(share as f32);
        let this = cx.entity().downgrade();
        let track = div()
            .id("time-track")
            .relative()
            .flex_1()
            .h(px(24.0))
            .cursor_pointer()
            .child(
                // Remembers where it is, for the pointer.
                canvas(
                    move |bounds, _, cx| {
                        let _ = this.update(cx, |this, _| this.track = bounds);
                    },
                    |_, (), _, _| {},
                )
                .absolute()
                .size_full(),
            )
            .child(
                div().absolute().top(px(10.0)).w_full().h(px(4.0)).rounded_full().bg(theme.muted),
            )
            .child(
                div().absolute().top(px(10.0)).w(place).h(px(4.0)).rounded_full().bg(theme.primary),
            )
            .child(
                div()
                    .absolute()
                    .top(px(5.0))
                    .left(place)
                    .ml(px(-7.0))
                    .size(px(14.0))
                    .rounded_full()
                    .bg(theme.background)
                    .border_2()
                    .border_color(theme.primary),
            )
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|this, event: &MouseDownEvent, window, cx| {
                    this.time_focus.focus(window, cx);
                    this.drag = Some(Drag::Time);
                    this.look_at_place(event.position.x, cx);
                }),
            );
        let number = |time: f64| div().w(px(78.0)).text_right().child(format!("{time:.3} s"));
        div()
            .flex_none()
            .id("time-bar")
            .key_context("TimeBar")
            .track_focus(&self.time_focus)
            .h_flex()
            .gap_3()
            .px_3()
            .py_1()
            .border_1()
            .border_color(if is_focused { theme.ring } else { theme.background })
            .child(number(time))
            .child(track)
            .child(number(end))
            .child(
                Button::new("now")
                    .label(if is_replay { "End" } else { "Now" })
                    .ghost()
                    .disabled(is_live)
                    .tooltip(if is_replay { "The last moment" } else { "Back to the present" })
                    .on_click(cx.listener(|this, _, _, cx| {
                        if let Some(document) = &mut this.document {
                            document.timeline_mut().go_live();
                        }
                        cx.notify();
                    })),
            )
    }

    /// Shows the moment at a place of the time bar.
    pub(super) fn look_at_place(&mut self, x: gpui::Pixels, cx: &mut Context<Self>) {
        let width = f32::from(self.track.size.width).max(1.0);
        let share = f64::from(f32::from(x - self.track.origin.x) / width);
        if let Some(document) = &mut self.document {
            document.timeline_mut().look_at_share(share);
        }
        cx.notify();
    }
}

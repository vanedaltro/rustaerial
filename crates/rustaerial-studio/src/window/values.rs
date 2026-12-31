//! The list of all named values, and changing one.

use std::ops::Range;

use gpui::prelude::*;
use gpui::{
    AnyElement, Context, Entity, KeyDownEvent, ScrollStrategy, Window, div, px, relative,
    uniform_list,
};
use gpui_component::button::{Button, ButtonVariants as _};
use gpui_component::input::{Input, InputEvent, InputState};
use gpui_component::{ActiveTheme as _, Disableable as _, IconName, Sizable as _, StyledExt as _};
use rustaerial_session::When;

use super::Studio;

impl Studio {
    /// Looks for the values again if another part was chosen or another text typed.
    pub(super) fn find_values(&mut self, cx: &mut Context<Self>) {
        let Some(document) = &self.document else { return };
        let wanted = (document.chosen(), self.search.read(cx).value().to_string());
        let wanted = (wanted.0, wanted.1, document.recording_name().is_some());
        if self.found_for.as_ref() == Some(&wanted) {
            return;
        }
        self.found = document.search(&wanted.1);
        self.found_for = Some(wanted);
        self.values_scroll.scroll_to_item(0, ScrollStrategy::Top);
    }

    pub(super) fn search_changed(
        &mut self,
        _: &Entity<InputState>,
        event: &InputEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        match event {
            InputEvent::Change => cx.notify(),
            InputEvent::PressEnter { .. } => {
                self.find_values(cx);
                self.values_focus.focus(window, cx);
                self.choose_value(self.found.first().copied(), window, cx);
            }
            _ => {}
        }
    }

    /// The new value is ready.
    pub(super) fn value_typed(
        &mut self,
        _: &Entity<InputState>,
        event: &InputEvent,
        _: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if matches!(event, InputEvent::PressEnter { .. }) {
            self.change_value(cx);
        }
    }

    fn change_value(&mut self, cx: &mut Context<Self>) {
        let typed = self.typed.read(cx).value();
        if let (Some(document), Some(value)) = (&mut self.document, self.value) {
            document.change(value, &typed);
            cx.notify();
        }
    }

    /// Shows more about a value, with a field to change it.
    fn choose_value(&mut self, value: Option<usize>, window: &mut Window, cx: &mut Context<Self>) {
        self.value = value;
        let text = match (&mut self.document, value) {
            (Some(document), Some(value)) => document.exact_text(value),
            _ => None,
        };
        let text = text.unwrap_or_default();
        self.typed.update(cx, |typed, cx| typed.set_value(text, window, cx));
        cx.notify();
    }

    fn plot_or_not(&mut self, value: usize, cx: &mut Context<Self>) {
        if let Some(document) = &mut self.document
            && document.has_curve(value)
        {
            document.plot_or_not(value);
            cx.notify();
        }
    }

    fn values_key(&mut self, event: &KeyDownEvent, window: &mut Window, cx: &mut Context<Self>) {
        let place =
            self.value.and_then(|value| self.found.iter().position(|found| *found == value));
        let last = self.found.len().saturating_sub(1);
        let to = match (event.keystroke.key.as_str(), place) {
            ("down", None) | ("home", _) => 0,
            ("down", Some(place)) => (place + 1).min(last),
            ("up", place) => place.unwrap_or(0).saturating_sub(1),
            ("pagedown", place) => (place.unwrap_or(0) + 10).min(last),
            ("pageup", place) => place.unwrap_or(0).saturating_sub(10),
            ("end", _) => last,
            ("space" | "p", Some(place)) => {
                self.plot_or_not(self.found[place], cx);
                cx.stop_propagation();
                return;
            }
            ("enter", Some(_)) => {
                self.typed.update(cx, |typed, cx| typed.focus(window, cx));
                cx.stop_propagation();
                return;
            }
            _ => return,
        };
        self.values_scroll.scroll_to_item(to, ScrollStrategy::Nearest);
        self.choose_value(self.found.get(to).copied(), window, cx);
        cx.stop_propagation();
    }

    fn value_rows(&mut self, range: Range<usize>, cx: &mut Context<Self>) -> Vec<AnyElement> {
        let Some(document) = &mut self.document else { return Vec::new() };
        // Below the chosen part, its own name says nothing new.
        let prefix = document.chosen().map(|part| format!("{}/", document.parts()[part].path));
        let theme = cx.theme().clone();
        let mut rows = Vec::new();
        for value in self.found.get(range).unwrap_or_default() {
            let value = *value;
            let Some(row) = document.row(value) else { continue };
            let has_curve = document.has_curve(value);
            let is_plotted = has_curve && document.plots.has(&row.info);
            let path = prefix.as_ref().and_then(|prefix| row.info.path.strip_prefix(prefix));
            let path = path.unwrap_or(&row.info.path).to_owned();
            let unit = if row.info.unit == "1" { "" } else { row.info.unit };
            let is_chosen = self.value == Some(value);
            rows.push(
                div()
                    .id(value)
                    .w_full()
                    .h(px(46.0))
                    .px_3()
                    .h_flex()
                    .gap_2()
                    .when(is_chosen, |row| row.bg(theme.list_active))
                    .hover(|row| row.bg(theme.list_hover))
                    .on_click(cx.listener(move |this, _, window, cx| {
                        this.values_focus.focus(window, cx);
                        this.choose_value(Some(value), window, cx);
                    }))
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .v_flex()
                            .child(
                                div()
                                    .h_flex()
                                    .gap_2()
                                    .child(div().flex_1().min_w(px(60.0)).truncate().child(path))
                                    .child(div().max_w(relative(0.6)).truncate().child(row.text))
                                    .child(div().text_color(theme.muted_foreground).child(unit)),
                            )
                            .child(
                                div()
                                    .text_xs()
                                    .text_color(theme.muted_foreground)
                                    .truncate()
                                    .child(row.info.description),
                            ),
                    )
                    .child(
                        Button::new(("plot", value))
                            .xsmall()
                            .ghost()
                            .tab_stop(false)
                            .icon(if is_plotted { IconName::Check } else { IconName::Plus })
                            .toggled(is_plotted)
                            .disabled(!has_curve)
                            .accessibility_label("Plot")
                            .tooltip(if is_plotted {
                                "Take it out of the plots"
                            } else {
                                "Plot it"
                            })
                            .on_click(cx.listener(move |this, _, _, cx| {
                                cx.stop_propagation();
                                this.plot_or_not(value, cx);
                            })),
                    )
                    .into_any_element(),
            );
        }
        rows
    }

    /// More about the chosen value.
    fn chosen_value(&mut self, cx: &mut Context<Self>) -> Option<impl IntoElement + use<>> {
        let row = self.document.as_mut()?.row(self.value?)?;
        let theme = cx.theme();
        let muted = theme.muted_foreground;
        let unit = match (row.info.unit, row.info.components) {
            ("" | "1", []) => String::new(),
            ("" | "1", parts) => parts.join(", "),
            (unit, []) => format!("in {unit}"),
            (unit, parts) => format!("{} in {unit}", parts.join(", ")),
        };
        let note = match (row.can_change, row.info.change) {
            (true, _) => None,
            (false, When::Never) => Some("It follows from other values and cannot be changed."),
            (false, When::AtStart) => {
                Some("It can only be changed before the first step. Reset first.")
            }
            (false, When::Always) => {
                Some("It belongs to a recording. Go back to the run to change it.")
            }
        };
        Some(
            div()
                .flex_none()
                .p_3()
                .v_flex()
                .gap_2()
                .border_t_1()
                .border_color(theme.border)
                .child(div().font_semibold().child(row.info.path))
                .child(div().text_color(muted).child(row.info.description))
                .when(row.can_change, |details| {
                    details.child(
                        div()
                            .h_flex()
                            .gap_2()
                            .child(Input::new(&self.typed).aria_label("New value"))
                            .child(
                                Button::new("set")
                                    .label("Set")
                                    .on_click(cx.listener(|this, _, _, cx| this.change_value(cx))),
                            ),
                    )
                })
                .when(!unit.is_empty(), |details| {
                    details.child(div().text_xs().text_color(muted).child(unit))
                })
                .children(note.map(|note| div().text_xs().text_color(muted).child(note))),
        )
    }

    pub(super) fn values(
        &mut self,
        window: &Window,
        cx: &mut Context<Self>,
    ) -> impl IntoElement + use<> {
        let details = self.chosen_value(cx);
        let theme = cx.theme();
        let is_focused = self.values_focus.is_focused(window);
        let count = self.found.len();
        let list = uniform_list(
            "value-rows",
            count,
            cx.processor(|this, range, _, cx| this.value_rows(range, cx)),
        )
        .track_scroll(&self.values_scroll)
        .size_full();
        let nothing = div()
            .p_3()
            .text_color(theme.muted_foreground)
            .child("No value has all these words in its name or description.");
        div()
            .size_full()
            .v_flex()
            .child(
                div().flex_none().p_2().child(
                    Input::new(&self.search)
                        .prefix(IconName::Search)
                        .cleanable(true)
                        .aria_label("Search all values"),
                ),
            )
            .child(
                div()
                    .id("values")
                    .key_context("Values")
                    .track_focus(&self.values_focus)
                    .on_key_down(cx.listener(Self::values_key))
                    .flex_1()
                    .min_h_0()
                    .border_1()
                    .border_color(if is_focused { theme.ring } else { theme.background })
                    .map(|place| if count == 0 { place.child(nothing) } else { place.child(list) }),
            )
            .children(details)
    }
}

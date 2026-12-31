//! The import of a CAD file: the list of its parts, and the steps with their fields.

use std::collections::HashMap;
use std::ops::Range;
use std::path::Path;

use gpui::prelude::*;
use gpui::{
    AnyElement, Context, Div, Entity, FocusHandle, KeyDownEvent, PathPromptOptions, ScrollStrategy,
    Subscription, UniformListScrollHandle, Window, div, px, uniform_list,
};
use gpui_component::alert::Alert;
use gpui_component::button::{Button, ButtonVariants as _};
use gpui_component::checkbox::Checkbox;
use gpui_component::input::{Input, InputEvent, InputState};
use gpui_component::menu::{DropdownMenu as _, PopupMenuItem};
use gpui_component::spinner::Spinner;
use gpui_component::{ActiveTheme as _, Disableable as _, Sizable as _, StyledExt as _};
use rustaerial_cad::{Confidence, Plan};

use super::view::Seen;
use super::{Studio, teller};
use crate::importing::fields::{Content, Field, Key};
use crate::importing::{Importing, Kind, Page, ThingRow, notes, rounded};
use crate::{Document, OpenRequest, Orbit};

/// What the window keeps for the fields.
pub(super) struct Forms {
    /// The text in each field, which hears what is typed.
    texts: HashMap<Key, (Entity<InputState>, Subscription)>,
    /// The edition of the import that the texts are from.
    edition: Option<usize>,
    /// What somebody typed since then. It stays as they typed it.
    typed: Option<Key>,
    scroll: UniformListScrollHandle,
    focus: FocusHandle,
    /// The part that the list showed last.
    shown: Option<usize>,
    /// The picture of the model that waits below.
    below: Option<Seen>,
}

impl Forms {
    pub(super) fn new(cx: &Context<Studio>) -> Self {
        Self {
            texts: HashMap::new(),
            edition: None,
            typed: None,
            scroll: UniformListScrollHandle::new(),
            focus: cx.focus_handle().tab_stop(true),
            shown: None,
            below: None,
        }
    }
}

impl Studio {
    /// The import that somebody guides now. The model that was open waits until it ends.
    #[must_use]
    pub fn importing(&self) -> Option<&Importing> {
        self.importing.as_ref()
    }

    /// The same, to do something with it.
    pub fn importing_mut(&mut self) -> Option<&mut Importing> {
        self.importing.as_mut()
    }

    /// The model that is open, unless an import is in front of it.
    pub(super) fn active(&self) -> Option<&Document> {
        self.document.as_ref().filter(|_| self.importing.is_none())
    }

    pub(super) fn active_mut(&mut self) -> Option<&mut Document> {
        self.document.as_mut().filter(|_| self.importing.is_none())
    }

    /// The camera of what is shown.
    pub(super) fn orbit_mut(&mut self) -> Option<&mut Orbit> {
        match &mut self.importing {
            Some(importing) => importing.orbit_mut(),
            None => self.document.as_mut().map(Document::orbit_mut),
        }
    }

    pub(super) fn see_all(&mut self) {
        match (&mut self.importing, &mut self.document) {
            (Some(importing), _) => importing.see_all(),
            (None, Some(document)) => document.see_all(),
            _ => {}
        }
    }

    /// Begins an import. The model that is open waits.
    pub(super) fn import(&mut self, path: &Path, window: &mut Window, cx: &mut Context<Self>) {
        let importing = match Importing::open(path, teller(&self.news)) {
            Ok(importing) => importing,
            Err(error) => {
                let name = path.file_name().unwrap_or(path.as_os_str()).to_string_lossy();
                self.refuse(name.into_owned(), error.to_string(), cx);
                return;
            }
        };
        if let Some(document) = &mut self.document {
            document.stop_flying();
            if document.is_running() {
                document.run_or_pause();
            }
        }
        window.set_window_title(&importing.title);
        if self.importing.is_none() {
            self.forms.below = self.seen.take();
        }
        self.close_picture(window);
        self.no_picture = None;
        self.importing = Some(importing);
        self.forms.edition = None;
        self.view_focus.focus(window, cx);
        cx.notify();
    }

    /// Ends the import without a model, and goes back to the one that was open.
    pub fn close_import(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if self.importing.take().is_none() {
            return;
        }
        self.close_picture(window);
        self.no_picture = None;
        self.seen = self.forms.below.take();
        let title = self.document.as_ref().map_or("rustaerial", |document| &document.title);
        window.set_window_title(title);
        self.view_focus.focus(window, cx);
        cx.notify();
    }

    /// Ends the import because a model is there.
    pub(super) fn leave_import(&mut self, window: &mut Window) {
        self.importing = None;
        if let Some(below) = self.forms.below.take() {
            self.close_picture(window);
            self.seen = Some(below);
        }
    }

    /// Takes over what is new in the import. Returns whether there is one.
    pub(super) fn refresh_import(&mut self, window: &mut Window, cx: &mut Context<Self>) -> bool {
        let Some(importing) = &mut self.importing else { return false };
        importing.update();
        if !importing.is_open() && importing.busy().is_none() {
            let problem = importing.problem().map(str::to_owned);
            let title = importing.title.clone();
            self.close_import(window, cx);
            // Whoever stopped it knows why.
            if let Some(problem) = problem {
                self.refuse(title, problem, cx);
            }
            return false;
        }
        if let Some(path) = importing.take_written() {
            self.open(OpenRequest::Model(path), window, cx);
        }
        self.take_picture(window);
        self.fill_fields(window, cx);
        let part = self.importing.as_ref().and_then(Importing::chosen_part);
        if part != self.forms.shown {
            self.forms.shown = part;
            if let Some(part) = part {
                self.forms.scroll.scroll_to_item(part, ScrollStrategy::Nearest);
            }
        }
        true
    }

    /// Puts into each field what it has, unless somebody types in it.
    fn fill_fields(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let Some(importing) = &self.importing else { return };
        let edition = Some(importing.edition());
        let is_new = self.forms.edition != edition;
        let typed = self.forms.typed.take();
        for Field { key, content, .. } in importing.fields() {
            let Content::Text(text) = content else { continue };
            if let Some((own, _)) = self.forms.texts.get(&key) {
                if is_new && typed != Some(key) {
                    own.update(cx, |own, cx| own.set_value(text, window, cx));
                }
                continue;
            }
            let own = cx.new(|cx| InputState::new(window, cx).default_value(text));
            let hears = cx.subscribe_in(&own, window, move |this, own, event, _, cx| {
                if matches!(event, InputEvent::Change) {
                    let text = own.read(cx).value();
                    this.set_field(key, &text, true, cx);
                }
            });
            self.forms.texts.insert(key, (own, hears));
        }
        self.forms.edition = edition;
    }

    fn set_field(&mut self, key: Key, text: &str, is_typed: bool, cx: &mut Context<Self>) {
        let Some(importing) = &mut self.importing else { return };
        let before = importing.edition();
        importing.set(key, text);
        if is_typed && importing.edition() != before {
            self.forms.typed = Some(key);
        }
        cx.notify();
    }

    /// Does something with the import when a button is pressed.
    fn on_import<F: Fn(&mut Importing) + 'static>(
        cx: &Context<Self>,
        what: F,
    ) -> impl Fn(&gpui::ClickEvent, &mut Window, &mut gpui::App) + use<F> + 'static {
        let this = cx.entity().downgrade();
        move |_, _, cx| {
            let _ = this.update(cx, |this, cx| {
                if let Some(importing) = &mut this.importing {
                    what(importing);
                }
                cx.notify();
            });
        }
    }

    fn field(&self, field: Field, is_busy: bool, cx: &mut Context<Self>) -> Div {
        let Field { key, label, help, content } = field;
        let theme = cx.theme();
        let (muted, danger) = (theme.muted_foreground, theme.danger);
        let wrong = self.importing.as_ref().and_then(|own| own.wrong(key)).map(str::to_owned);
        let this = cx.entity().downgrade();
        let id = format!("{key:?}");
        let control = match content {
            Content::Text(_) => match self.forms.texts.get(&key) {
                Some((own, _)) => Input::new(own)
                    .small()
                    .disabled(is_busy)
                    .aria_label(label.clone())
                    .into_any_element(),
                None => div().into_any_element(),
            },
            Content::Choice(names, chosen) => {
                let shown = chosen.map_or("Choose".into(), |chosen| names[chosen].clone());
                Button::new(gpui::SharedString::from(id))
                    .small()
                    .label(shown.clone())
                    .accessibility_label(format!("{label}: {shown}"))
                    .dropdown_caret(true)
                    .disabled(is_busy)
                    .dropdown_menu(move |menu, _, _| {
                        names.iter().enumerate().fold(menu, |menu, (index, name)| {
                            let (this, text) = (this.clone(), name.clone());
                            let item = PopupMenuItem::new(name.clone());
                            let item = item.checked(chosen == Some(index));
                            menu.item(item.on_click(move |_, _, cx| {
                                let set = |this: &mut Self, cx: &mut Context<Self>| {
                                    this.set_field(key, &text, false, cx);
                                };
                                let _ = this.update(cx, set);
                            }))
                        })
                    })
                    .into_any_element()
            }
            Content::Flag(is_set) => Checkbox::new(gpui::SharedString::from(id))
                .checked(is_set)
                .disabled(is_busy)
                .accessibility_label(label.clone())
                .on_click(cx.listener(move |this, is_set: &bool, _, cx| {
                    this.set_field(key, &is_set.to_string(), false, cx);
                }))
                .into_any_element(),
        };
        div()
            .v_flex()
            .gap_0p5()
            .child(
                div()
                    .h_flex()
                    .gap_2()
                    .child(div().flex_1().min_w_0().child(label))
                    .child(div().w(px(150.0)).flex_none().child(control)),
            )
            .children(wrong.map(|wrong| div().text_xs().text_color(danger).child(wrong)))
            .when(!help.is_empty(), |own| own.child(div().text_xs().text_color(muted).child(help)))
    }

    fn part_rows(&self, range: Range<usize>, cx: &mut Context<Self>) -> Vec<AnyElement> {
        let Some(importing) = &self.importing else { return Vec::new() };
        let theme = cx.theme().clone();
        let muted = theme.muted_foreground;
        let chosen = importing.chosen_part();
        let rows = importing.parts().iter().enumerate().skip(range.start).take(range.len());
        let rows = rows.map(|(index, row)| {
            #[allow(clippy::cast_precision_loss, reason = "it is never that deep")]
            let depth = px(12.0 * row.depth.min(12) as f32 + 8.0);
            let role = if row.is_guess && !row.role.is_empty() {
                format!("{}?", row.role)
            } else {
                row.role.to_owned()
            };
            div()
                .id(index)
                .w_full()
                .h(px(24.0))
                .pl(depth)
                .pr_2()
                .h_flex()
                .gap_2()
                .when(chosen == Some(index), |own| own.bg(theme.list_active))
                .hover(|own| own.bg(theme.list_hover))
                .on_click(cx.listener(move |this, _, window, cx| {
                    this.forms.focus.focus(window, cx);
                    this.choose_import_part(Some(index), cx);
                }))
                .child(div().flex_1().min_w(px(40.0)).truncate().child(row.name.clone()))
                .child(div().text_xs().text_color(muted).child(role))
                .child(div().text_xs().text_color(muted).child(row.mass.clone()))
                .into_any_element()
        });
        rows.collect()
    }

    fn choose_import_part(&mut self, part: Option<usize>, cx: &mut Context<Self>) {
        if let Some(importing) = &mut self.importing {
            importing.choose_part(part);
        }
        cx.notify();
    }

    fn parts_key(&mut self, event: &KeyDownEvent, _: &mut Window, cx: &mut Context<Self>) {
        let Some(importing) = &self.importing else { return };
        let chosen = importing.chosen_part();
        let last = importing.parts().len().saturating_sub(1);
        let to = match event.keystroke.key.as_str() {
            "down" => chosen.map_or(0, |own| (own + 1).min(last)),
            "up" => chosen.unwrap_or(0).saturating_sub(1),
            "pagedown" => (chosen.unwrap_or(0) + 10).min(last),
            "pageup" => chosen.unwrap_or(0).saturating_sub(10),
            "home" => 0,
            "end" => last,
            _ => return,
        };
        self.choose_import_part(Some(to), cx);
        cx.stop_propagation();
    }

    /// The list of all parts of the file.
    pub(super) fn import_parts(
        &self,
        window: &Window,
        cx: &mut Context<Self>,
    ) -> impl IntoElement + use<> {
        let count = self.importing.as_ref().map_or(0, |own| own.parts().len());
        let title = self.importing.as_ref().map(|own| own.title.clone());
        let is_focused = self.forms.focus.is_focused(window);
        let border = if is_focused { cx.theme().ring } else { cx.theme().background };
        let rows = cx.processor(|this, range, _, cx| this.part_rows(range, cx));
        div()
            .size_full()
            .v_flex()
            .child(div().px_3().py_2().font_semibold().truncate().children(title))
            .child(
                div()
                    .id("import-parts")
                    .key_context("Values")
                    .track_focus(&self.forms.focus)
                    .on_key_down(cx.listener(Self::parts_key))
                    .flex_1()
                    .min_h_0()
                    .border_1()
                    .border_color(border)
                    .child(
                        uniform_list("import-part-rows", count, rows)
                            .track_scroll(&self.forms.scroll)
                            .size_full(),
                    ),
            )
    }

    /// The steps, and what belongs to the one that is shown.
    pub(super) fn import_steps(&self, cx: &mut Context<Self>) -> impl IntoElement + use<> {
        let Some(importing) = &self.importing else { return div() };
        let page = importing.page();
        let busy = importing.busy();
        let is_busy = busy.is_some();
        let border = cx.theme().border;
        let steps = Page::ALL.iter().zip(1..).map(|(own, number)| {
            Button::new(own.title())
                .small()
                .when(*own == page, Button::outline)
                .when(*own != page, Button::ghost)
                .label(format!("{number} {}", own.title()))
                .toggled(*own == page)
                .on_click(Self::on_import(cx, |importing| importing.go_to(*own)))
        });
        let steps = div().flex_none().h_flex().gap_1().p_2().children(steps.collect::<Vec<_>>());
        let content = match page {
            Page::Size => self.size_page(importing, is_busy, cx),
            Page::Parts => self.parts_page(importing, is_busy, cx),
            Page::Things => self.things_page(importing, is_busy, cx),
            Page::Drive => {
                let about = "Without a motor, a controller gives the thrust of each rotor. With a \
                             battery and a motor, it gives how far the throttle is open.";
                div().v_flex().gap_3().child(about).children(self.fields(is_busy, cx))
            }
            Page::Finish => Self::finish_page(importing, is_busy, cx),
        };
        let close = cx.listener(|this, _: &gpui::ClickEvent, window, cx| {
            this.close_import(window, cx);
        });
        let foot = div()
            .flex_none()
            .h_flex()
            .gap_2()
            .p_3()
            .border_t_1()
            .border_color(border)
            .child(Button::new("close-import").small().ghost().label("Close").on_click(close))
            .children(busy.map(|busy| {
                let stop = Self::on_import(cx, Importing::stop);
                div()
                    .h_flex()
                    .gap_2()
                    .child(Spinner::new().small())
                    .child(busy)
                    .child(Button::new("stop-import").small().label("Stop").on_click(stop))
            }))
            .child(div().flex_1())
            .when(page != Page::Finish, |foot| {
                let next = Self::on_import(cx, Importing::go_on);
                foot.child(Button::new("next").small().primary().label("Next").on_click(next))
            });
        div()
            .size_full()
            .v_flex()
            .child(steps)
            .child(
                div()
                    .id("import-page")
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scroll()
                    .px_3()
                    .pb_3()
                    .child(content),
            )
            .child(foot)
    }

    fn fields(&self, is_busy: bool, cx: &mut Context<Self>) -> Vec<Div> {
        let fields = self.importing.as_ref().map_or_default(Importing::fields);
        fields.into_iter().map(|field| self.field(field, is_busy, cx)).collect()
    }

    fn size_page(&self, importing: &Importing, is_busy: bool, cx: &mut Context<Self>) -> Div {
        let size = importing.size().map(|size| {
            let [long, wide, high] = size.map(|side| rounded(side * 1e3, 4));
            div()
                .v_flex()
                .child(div().font_semibold().child("The vehicle is"))
                .child(format!("{long} mm long, {wide} mm wide and {high} mm high."))
        });
        let unit = importing.unit_guess().map(|unit| {
            let text = format!("The unit may be {}: {}.", unit.length, unit.reason);
            let name = unit.length.to_string();
            guess(
                text,
                Button::new("agree-unit")
                    .small()
                    .label("Agree")
                    .disabled(is_busy)
                    .on_click(Self::on_import(cx, move |own| own.set(Key::Unit, &name))),
            )
        });
        let axes = importing.axes_guess().map(|(axes, reason)| {
            let (up, front) = (axes.up.name(), axes.front.name());
            let text = format!("It seems that {up} is up and {front} in front: {reason}.");
            guess(
                text,
                Button::new("agree-axes")
                    .small()
                    .label("Turn it")
                    .disabled(is_busy)
                    .on_click(Self::on_import(cx, Importing::accept_axes)),
            )
        });
        div()
            .v_flex()
            .gap_3()
            .children(size)
            .children(unit)
            .children(axes)
            .children(self.fields(is_busy, cx))
    }

    fn parts_page(&self, importing: &Importing, is_busy: bool, cx: &mut Context<Self>) -> Div {
        let muted = cx.theme().muted_foreground;
        let settings = importing.settings();
        let has_guess = settings.parts.iter().any(|own| !own.confirmed);
        let agree = has_guess.then(|| {
            guess(
                "Parts with a question mark got their role by their name or shape.".into(),
                Button::new("agree-parts")
                    .small()
                    .label("Agree with all")
                    .disabled(is_busy)
                    .on_click(Self::on_import(cx, |own| own.accept(Page::Parts))),
            )
        });
        let part = importing.chosen_part().and_then(|part| importing.assembly()?.parts.get(part));
        let title = part.map_or("Click a part to say what it is", |part| &part.path).to_owned();
        let known = part.and_then(|part| settings.parts.iter().find(|own| own.path == part.path));
        let reason = known.map(|own| own.reason.clone()).filter(|reason| !reason.is_empty());
        let mut whole = self.fields(is_busy, cx);
        let own = whole.split_off(whole.len().min(2));
        div()
            .v_flex()
            .gap_3()
            .children(agree)
            .children(whole)
            .child(div().font_semibold().child(title))
            .children(reason.map(|reason| div().text_xs().text_color(muted).child(reason)))
            .children(own)
    }

    fn thing_row(
        row: ThingRow,
        is_chosen: bool,
        index: usize,
        cx: &mut Context<Self>,
    ) -> AnyElement {
        let theme = cx.theme().clone();
        let thing = row.thing;
        let sure = match row.confidence {
            Some(Confidence::High) => "sure",
            Some(Confidence::Medium) => "likely",
            Some(Confidence::Low) => "unsure",
            None => "",
        };
        let choose = move |this: &mut Self, cx: &mut Context<Self>| {
            if let Some(importing) = &mut this.importing {
                importing.choose_thing(if is_chosen { None } else { Some(thing) });
            }
            cx.notify();
        };
        let confirm = cx.listener(move |this, is_confirmed: &bool, _, cx| {
            if let Some(importing) = &mut this.importing {
                importing.confirm(thing, *is_confirmed);
            }
            cx.notify();
        });
        div()
            .h_flex()
            .gap_2()
            .px_1()
            .rounded(theme.radius)
            .when(is_chosen, |own| own.bg(theme.list_active))
            .child(
                Checkbox::new(("agree", index))
                    .checked(row.is_confirmed)
                    .accessibility_label(format!("{} is in the model", row.name))
                    .on_click(confirm),
            )
            .child(
                Button::new(("thing", index))
                    .small()
                    .ghost()
                    .label(row.name)
                    .toggled(is_chosen)
                    .on_click(cx.listener(move |this, _, _, cx| choose(this, cx))),
            )
            .child(div().flex_1().min_w_0().text_xs().text_color(theme.muted_foreground).child(
                match (is_chosen, sure) {
                    (false, _) => sure.to_owned(),
                    (true, "") => row.reason,
                    (true, _) => format!("{sure}: {}", row.reason),
                },
            ))
            .into_any_element()
    }

    fn things_page(&self, importing: &Importing, is_busy: bool, cx: &mut Context<Self>) -> Div {
        let muted = cx.theme().muted_foreground;
        let chosen = importing.chosen_thing();
        let rows = importing.things();
        let has_guess = rows.iter().any(|row| !row.is_confirmed);
        let is_empty = rows.is_empty();
        let rows: Vec<AnyElement> = (rows.into_iter().enumerate())
            .map(|(index, row)| Self::thing_row(row.clone(), chosen == Some(row.thing), index, cx))
            .collect();
        let part = importing.chosen_part().and_then(|part| importing.parts().get(part));
        let put = |id: &'static str, kind: Kind| {
            Button::new(id)
                .small()
                .label(id)
                .disabled(is_busy || part.is_none())
                .on_click(Self::on_import(cx, move |own| own.add(kind)))
        };
        let put = div()
            .h_flex()
            .gap_2()
            .child(put("Rotor", Kind::Rotor))
            .child(put("Joint", Kind::Joint))
            .child(put("Sensor", Kind::Sensor));
        let where_to = match part {
            Some(part) => format!("Put something at '{}':", part.name),
            None => "To put something at a part, click the part first:".into(),
        };
        let about = if is_empty {
            "No rotors, joints or sensors were found."
        } else {
            "Only what has a tick gets into the model."
        };
        div()
            .v_flex()
            .gap_3()
            .child(div().text_color(muted).child(about))
            .child(div().v_flex().gap_1().children(rows))
            .when(has_guess, |own| {
                own.child(
                    div().h_flex().child(
                        Button::new("agree-things")
                            .small()
                            .label("Agree with all")
                            .disabled(is_busy)
                            .on_click(Self::on_import(cx, |own| own.accept(Page::Things))),
                    ),
                )
            })
            .child(div().v_flex().gap_1().child(where_to).child(put))
            .children(self.fields(is_busy, cx))
            .when(chosen.is_some(), |own| {
                own.child(
                    div()
                        .h_flex()
                        .gap_2()
                        .child(
                            Button::new("reverse")
                                .small()
                                .label("Turn the axis around")
                                .disabled(is_busy)
                                .on_click(Self::on_import(cx, Importing::reverse)),
                        )
                        .child(
                            Button::new("remove")
                                .small()
                                .label("Remove")
                                .disabled(is_busy)
                                .on_click(Self::on_import(cx, Importing::remove)),
                        ),
                )
            })
    }

    fn finish_page(importing: &Importing, is_busy: bool, cx: &mut Context<Self>) -> Div {
        let muted = cx.theme().muted_foreground;
        let (lines, notes) = match importing.draft() {
            None => (vec!["Calculating the mass".to_owned()], Vec::new()),
            Some(Err(error)) => {
                (vec!["There can be no model yet:".to_owned()], vec![error.to_string()])
            }
            Some(Ok(plan)) => (summary(plan), notes(plan)),
        };
        let can_write = matches!(importing.draft(), Some(Ok(_))) && !is_busy;
        let folder = importing.folder().display().to_string();
        let choose = cx.listener(|_, _: &gpui::ClickEvent, window, cx| {
            Self::choose_folder(window, cx);
        });
        let there = importing.in_the_way().map(|there| {
            let names = there.iter().take(5).filter_map(|path| path.file_name());
            let names: Vec<_> = names.map(|name| name.to_string_lossy()).collect();
            let more = if there.len() > 5 { " and more" } else { "" };
            let text = format!("The folder has {}{more} already.", names.join(", "));
            let replace = Self::on_import(cx, |own| own.replace(true));
            let keep = Self::on_import(cx, |own| own.replace(false));
            div().v_flex().gap_2().child(Alert::warning("in-the-way", text)).child(
                div()
                    .h_flex()
                    .gap_2()
                    .child(
                        Button::new("replace").small().danger().label("Replace").on_click(replace),
                    )
                    .child(Button::new("keep").small().label("Keep them").on_click(keep)),
            )
        });
        div()
            .v_flex()
            .gap_3()
            .child(div().v_flex().gap_1().children(lines))
            .when(!notes.is_empty(), |own| {
                own.child(div().font_semibold().child("What to know"))
                    .children(notes.into_iter().map(|note| div().child(note)))
            })
            .child(
                div()
                    .v_flex()
                    .gap_1()
                    .child(div().font_semibold().child("Folder of the model"))
                    .child(div().text_xs().text_color(muted).child(folder))
                    .child(div().h_flex().child(
                        Button::new("folder").small().label("Choose another").on_click(choose),
                    )),
            )
            .children(there)
            .child(
                div().h_flex().child(
                    Button::new("write")
                        .primary()
                        .label("Write and open the model")
                        .disabled(!can_write)
                        .on_click(Self::on_import(cx, Importing::write)),
                ),
            )
    }

    fn choose_folder(window: &mut Window, cx: &mut Context<Self>) {
        let options = PathPromptOptions {
            files: false,
            directories: true,
            multiple: false,
            prompt: Some("Write here".into()),
        };
        let chosen = cx.prompt_for_paths(options);
        cx.spawn_in(window, async move |this, cx| {
            let Ok(chosen) = chosen.await else { return };
            let _ = this.update_in(cx, |this, _, cx| match (chosen, &mut this.importing) {
                (Ok(Some(paths)), Some(importing)) => {
                    if let Some(folder) = paths.into_iter().next() {
                        importing.set_folder(folder);
                    }
                    cx.notify();
                }
                (Err(error), _) => this.refuse("The dialog".into(), error.to_string(), cx),
                _ => {}
            });
        })
        .detach();
    }
}

/// Something that was guessed, with the button to agree.
fn guess(text: String, button: Button) -> Div {
    div()
        .v_flex()
        .gap_2()
        .child(Alert::info(gpui::SharedString::from(text.clone()), text))
        .child(div().h_flex().child(button))
}

/// Mass and balance of the model.
fn summary(plan: &Plan) -> Vec<String> {
    let millimetres = |length: f64| rounded((length * 1e6).round() / 1e3, 6);
    let mut lines = vec![format!("Mass: {} g", rounded(plan.mass() * 1e3, 4))];
    let [front, left, up] = plan.center().to_array().map(millimetres);
    lines.push(format!("Centre of mass: {front} mm to the front, {left} to the left, {up} up"));
    if let Some([front, left]) = plan.balance() {
        let way = front.hypot(left);
        lines.push(if way < 1e-4 {
            "Balance: in the middle of the rotors".into()
        } else {
            format!("Balance: {} mm beside the middle of the rotors", rounded(way * 1e3, 3))
        });
    }
    let count = |count: usize, what: &str| match count {
        1 => format!("1 {what}"),
        _ => format!("{count} {what}s"),
    };
    let bodies = plan.bodies.len().saturating_sub(1);
    lines.push(format!(
        "{}, {} and {}",
        count(plan.rotors.len(), "rotor"),
        count(bodies, "joint"),
        count(plan.sensors.len(), "sensor"),
    ));
    lines
}

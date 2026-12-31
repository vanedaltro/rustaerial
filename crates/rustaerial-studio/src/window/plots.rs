//! The plots.

use gpui::prelude::*;
use gpui::{
    AnyElement, App, Bounds, Context, Hsla, MouseButton, MouseDownEvent, MouseMoveEvent,
    PathBuilder, Pixels, Window, canvas, div, fill, point, px, relative, size,
};
use gpui_component::button::{Button, ButtonVariants as _};
use gpui_component::menu::{DropdownMenu as _, PopupMenuItem};
use gpui_component::{ActiveTheme as _, IconName, Sizable as _, StyledExt as _};

use super::Studio;
use super::theme::curve_color;
use super::view::Drag;
use crate::document::number_text;
use crate::plots::{Plot, share, ticks};

/// Room for the numbers on the left.
const LEFT: Pixels = px(64.0);
const RIGHT: Pixels = px(12.0);
/// How many seconds can be chosen, or all.
const SPANS: [Option<f64>; 5] = [Some(2.0), Some(10.0), Some(30.0), Some(120.0), None];

fn span_text(span: Option<f64>) -> String {
    span.map_or("Whole run".into(), |span| format!("Last {span} s"))
}

/// A tick that is exactly as long as it needs to be.
fn tick_text(value: f64, decimals: usize) -> String {
    if value.abs() >= 1e6 || (decimals > 6 && value != 0.0) {
        format!("{value:.2e}")
    } else {
        format!("{value:.decimals$}")
    }
}

/// The lines of a plot, ready to be painted.
struct Lines {
    curves: Vec<(Hsla, Vec<Vec<[f64; 2]>>)>,
    times: [f64; 2],
    values: [f64; 2],
}

impl Lines {
    fn paint(self, bounds: Bounds<Pixels>, window: &mut Window) {
        #[allow(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let place = |[time, value]: [f64; 2]| {
            // A line that leaves the plot is cut there, but its slope must stay.
            let across = share(self.times, time).clamp(-10.0, 10.0) as f32;
            let up = share(self.values, value).clamp(-10.0, 10.0) as f32;
            let origin = bounds.origin;
            point(origin.x + bounds.size.width * across, origin.y + bounds.size.height * (1.0 - up))
        };
        for (color, pieces) in self.curves {
            for piece in pieces {
                if let [single] = piece[..] {
                    let corner = place(single) - point(px(1.5), px(1.5));
                    window.paint_quad(fill(Bounds::new(corner, size(px(3.0), px(3.0))), color));
                    continue;
                }
                let mut path = PathBuilder::stroke(px(2.0));
                for (number, point) in piece.into_iter().enumerate() {
                    if number == 0 {
                        path.move_to(place(point));
                    } else {
                        path.line_to(place(point));
                    }
                }
                if let Ok(path) = path.build() {
                    window.paint_path(path, color);
                }
            }
        }
    }
}

impl Studio {
    /// The time at a place of the plots.
    fn time_at(&self, x: Pixels) -> Option<f64> {
        let document = self.document.as_ref()?;
        let [first, last] = document.plots.times(document.timeline());
        let width = f32::from(self.plot_place.size.width).max(1.0);
        let share = f64::from(f32::from(x - self.plot_place.origin.x) / width);
        Some(first + (last - first) * share)
    }

    /// Shows the moment under the pointer.
    pub(super) fn look_at_pointed(&mut self, x: Pixels, cx: &mut Context<Self>) {
        let time = self.time_at(x);
        if let (Some(document), Some(time)) = (&mut self.document, time) {
            document.timeline_mut().look_at(time);
            self.pointed = None;
            cx.notify();
        }
    }

    pub(super) fn plots(&mut self, window: &Window, cx: &mut Context<Self>) -> AnyElement {
        let Some(document) = &self.document else { return div().into_any_element() };
        let theme = cx.theme();
        let span = document.plots.span;
        let times = document.plots.times(document.timeline());
        let shown = document.timeline().shown().time();
        let is_pointed = self.pointed.is_some();
        let hint = match self.pointed {
            Some(time) => format!("Values at {time:.3} s"),
            None => format!("Values at {shown:.3} s"),
        };
        let this = cx.entity().downgrade();
        let spans = Button::new("span")
            .label(span_text(span))
            .small()
            .ghost()
            .dropdown_caret(true)
            .tooltip("How much of the run the plots show")
            .dropdown_menu(move |menu, _, _| {
                SPANS.iter().fold(menu, |menu, choice| {
                    let (this, choice) = (this.clone(), *choice);
                    let item = PopupMenuItem::new(span_text(choice)).checked(choice == span);
                    menu.item(item.on_click(move |_, _, cx| {
                        let _ = this.update(cx, |this, cx| {
                            if let Some(document) = &mut this.document {
                                document.plots.span = choice;
                            }
                            cx.notify();
                        });
                    }))
                })
            });
        let head = div()
            .flex_none()
            .h_flex()
            .gap_3()
            .px_3()
            .py_1()
            .child(div().font_semibold().child("Plots"))
            .child(
                div()
                    .flex_1()
                    .text_xs()
                    .text_color(if is_pointed { theme.foreground } else { theme.muted_foreground })
                    .child(hint),
            )
            .child(spans);
        let count = document.plots.list.len();
        let marks = [Some(shown), self.pointed];
        let plots: Vec<AnyElement> =
            (0..count).filter_map(|number| self.plot(number, times, marks, window, cx)).collect();
        div()
            .size_full()
            .v_flex()
            .border_t_1()
            .border_color(cx.theme().border)
            .child(head)
            .child(
                div()
                    .id("plots")
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scroll()
                    .child(div().v_flex().min_h_full().gap_2().px_1().pb_2().children(plots)),
            )
            .into_any_element()
    }

    fn plot(
        &mut self,
        number: usize,
        times: [f64; 2],
        marks: [Option<f64>; 2],
        window: &Window,
        cx: &mut Context<Self>,
    ) -> Option<AnyElement> {
        // As many columns as pixels, so nothing is painted twice.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a size")]
        let columns = (f32::from(self.plot_place.size.width) * window.scale_factor()) as usize;
        let document = self.document.as_mut()?;
        let time = marks[1].or(marks[0])?;
        let moment = document.moment_at(time);
        let plot: &Plot = document.plots.list.get(number)?;
        let values = plot.values(times);
        let unit = if plot.unit == "1" { "" } else { plot.unit };
        let legend: Vec<(String, usize)> =
            plot.curves.iter().map(|curve| (curve.path.clone(), curve.color)).collect();
        let columns = columns.clamp(100, 8000);
        let line = |curve: &crate::plots::Curve| {
            (curve_color(curve.color, cx), curve.line(times, columns))
        };
        let lines = Lines { curves: plot.curves.iter().map(line).collect(), times, values };
        let legend: Vec<AnyElement> = legend
            .into_iter()
            .map(|(path, color)| {
                let value = document.number_at(&moment, &path);
                legend_entry(path, value, unit, curve_color(color, cx), cx)
            })
            .collect();
        let area = Self::plot_area(number, lines, marks, cx);
        Some(
            div()
                .flex_1()
                .min_h(px(130.0))
                .v_flex()
                .child(div().flex().flex_wrap().gap_x_3().pl(LEFT).pr(RIGHT).children(legend))
                .child(area)
                .into_any_element(),
        )
    }

    /// The lines, with a grid and its numbers.
    fn plot_area(
        number: usize,
        lines: Lines,
        marks: [Option<f64>; 2],
        cx: &mut Context<Self>,
    ) -> impl IntoElement + use<> {
        let theme = cx.theme();
        let (times, values) = (lines.times, lines.values);
        let text = || div().absolute().text_xs().text_color(theme.muted_foreground);
        #[allow(clippy::cast_possible_truncation, reason = "a place on the screen")]
        let place = |range, value| relative(share(range, value) as f32);
        let (across, decimals) = ticks(times, 6);
        let across: Vec<AnyElement> = across
            .into_iter()
            .map(|time| {
                let label = div().w(px(60.0)).ml(px(-30.0)).text_center();
                let label = label.child(format!("{} s", tick_text(time, decimals)));
                text().top(relative(1.0)).left(place(times, time)).child(label).into_any_element()
            })
            .collect();
        let (up, decimals) = ticks(values, 3);
        let up: Vec<AnyElement> = up
            .into_iter()
            .flat_map(|value| {
                let top = place([values[1], values[0]], value);
                // Its width is said, because it is outside of what it belongs to and would wrap.
                let label = text().left(-LEFT).w(LEFT - px(6.0)).text_right();
                let label = label.top(top).mt(px(-8.0));
                let line = div().absolute().left_0().top(top).w_full().h(px(1.0));
                [
                    line.bg(theme.border.opacity(0.6)).into_any_element(),
                    label.child(tick_text(value, decimals)).into_any_element(),
                ]
            })
            .collect();
        let marks = marks.into_iter().enumerate().filter_map(|(number, time)| {
            let time = time.filter(|time| (times[0]..=times[1]).contains(time))?;
            let color = if number == 0 { theme.foreground } else { theme.muted_foreground };
            let line = div().absolute().top_0().left(place(times, time)).w(px(1.0)).h_full();
            Some(line.bg(color.opacity(0.7)))
        });
        let marks: Vec<_> = marks.collect();
        let this = cx.entity().downgrade();
        let curves = canvas(
            move |bounds, _, cx| {
                let _ = this.update(cx, |this, _| this.plot_place = bounds);
            },
            move |bounds, (), window, _| {
                let mask = gpui::ContentMask { bounds };
                window.with_content_mask(Some(mask), |window| lines.paint(bounds, window));
            },
        );
        div().relative().flex_1().min_h(px(80.0)).child(
            div()
                .id(("plot-area", number))
                .absolute()
                .top(px(8.0))
                .bottom(px(20.0))
                .left(LEFT)
                .right(RIGHT)
                .cursor_crosshair()
                .children(up)
                .children(across)
                .child(curves.absolute().size_full())
                .children(marks)
                .on_mouse_move(cx.listener(|this, event: &MouseMoveEvent, _, cx| {
                    if this.drag.is_none() {
                        this.pointed = this.time_at(event.position.x);
                        cx.notify();
                    }
                }))
                .on_hover(cx.listener(|this, is_over: &bool, _, cx| {
                    if !is_over {
                        this.pointed = None;
                        cx.notify();
                    }
                }))
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(|this, event: &MouseDownEvent, _, cx| {
                        this.drag = Some(Drag::Plot);
                        this.look_at_pointed(event.position.x, cx);
                    }),
                ),
        )
    }
}

/// The colour, name and value of a curve, with a button that takes it away.
fn legend_entry(
    path: String,
    value: Option<f64>,
    unit: &str,
    color: Hsla,
    cx: &mut Context<Studio>,
) -> AnyElement {
    let value = value.map_or("no value".into(), |value| format!("{} {unit}", number_text(value)));
    let id = gpui::ElementId::Name(format!("remove {path}").into());
    let muted = App::theme(cx).muted_foreground;
    div()
        .h_flex()
        .gap_1p5()
        .text_xs()
        .child(div().w(px(12.0)).h(px(3.0)).rounded_full().bg(color))
        .child(path.clone())
        .child(div().min_w(px(64.0)).text_color(muted).child(value))
        .child(
            Button::new(id)
                .xsmall()
                .ghost()
                .icon(IconName::Close)
                .accessibility_label(format!("Take {path} out of the plots"))
                .on_click(cx.listener(move |this, _, _, cx| {
                    if let Some(document) = &mut this.document {
                        document.plots.remove_path(&path);
                    }
                    cx.notify();
                })),
        )
        .into_any_element()
}

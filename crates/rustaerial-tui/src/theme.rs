//! Colours, for terminals that have many, few or none.

use termite::{
    AttributedStyle, Color, ColorDepth, ColorPolicy, Error, NoColorPreference, Session, Style,
    TextAttributes, ThemeAppearance, ThemePalette,
};

/// Which colours the app uses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Look {
    /// The colours that the terminal has for its own text, so it fits light and dark ones.
    #[default]
    Terminal,
    /// Light text on dark.
    Dark,
    /// Dark text on light.
    Light,
}

/// How many colours a terminal has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Colours {
    None,
    /// The 16 that have names. What they look like is a setting of the terminal.
    Few,
    /// 256.
    Many,
    /// All.
    Full,
}

impl Colours {
    /// What the terminal of this process says about itself.
    pub fn detect() -> Self {
        Self::from_variables(|name| std::env::var(name).ok())
    }

    fn from_variables(variable: impl Fn(&str) -> Option<String>) -> Self {
        let get = |name| variable(name).unwrap_or_default();
        // See https://no-color.org.
        if !get("NO_COLOR").is_empty() {
            return Self::None;
        }
        let term = get("TERM");
        // Only TERM gets through a remote connection, so names count as well.
        let full = ["direct", "kitty", "ghostty", "alacritty", "wezterm", "foot", "truecolor"];
        if cfg!(windows)
            || matches!(get("COLORTERM").as_str(), "truecolor" | "24bit")
            || full.iter().any(|name| term.contains(name))
        {
            Self::Full
        } else if term.contains("256") {
            Self::Many
        } else if term.starts_with("vt") {
            Self::None
        } else {
            Self::Few
        }
    }
}

/// What a piece of text is, from which its colour follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ink {
    /// Ordinary text.
    Text,
    /// Less important: units, lines, what is not known.
    Faint,
    /// Titles and the numbers that one looks for.
    Strong,
    /// Keys, and what has the keys.
    Accent,
    /// All is well.
    Good,
    /// Something to look at.
    Warning,
    /// Something is wrong.
    Bad,
    /// The row that is chosen.
    Chosen,
    /// One of the curves of a plot, counted from 0. Those beyond the last begin again.
    Curve(usize),
}

const CURVES: usize = 6;

/// The nearest of the 216 colours that have the numbers from 16 to 231 in every terminal with
/// 256.
fn nearest(color: Color) -> Color {
    let Color::Rgb(red, green, blue) = color else { return color };
    let [red, green, blue] = [red, green, blue].map(|part| (u16::from(part) * 5 + 127) / 255);
    u8::try_from(16 + 36 * red + 6 * green + blue).map_or(color, Color::Indexed)
}

/// The colours of the app in this terminal.
#[derive(Clone, Debug)]
pub struct Theme {
    pub look: Look,
    pub colours: Colours,
    base: Style,
    faint: Color,
    accent: Color,
    good: Color,
    warning: Color,
    bad: Color,
    curves: [Color; CURVES],
}

impl Theme {
    /// With 16 colours or none, there is only the look of the terminal.
    pub fn new(look: Look, colours: Colours) -> Self {
        let has_own = matches!(colours, Colours::Many | Colours::Full);
        match look {
            Look::Dark if has_own => Self::own(look, colours, ThemeAppearance::Dark),
            Look::Light if has_own => Self::own(look, colours, ThemeAppearance::Light),
            _ => Self {
                look: Look::Terminal,
                colours,
                base: Style::new(),
                faint: Color::Default,
                accent: Color::Cyan,
                good: Color::Green,
                warning: Color::Yellow,
                bad: Color::Red,
                // Blue comes late: many dark terminals have one that is hard to see.
                curves: [
                    Color::Cyan,
                    Color::Magenta,
                    Color::Green,
                    Color::Yellow,
                    Color::Red,
                    Color::Blue,
                ],
            },
        }
    }

    fn own(look: Look, colours: Colours, appearance: ThemeAppearance) -> Self {
        // With 256 colours, each becomes the nearest one. These begin with more contrast, so
        // that enough of it is left.
        let tokens = match colours {
            Colours::Full => ThemePalette::built_in(appearance),
            _ => ThemePalette::high_contrast(appearance),
        }
        .tokens;
        let color = |name: &str| {
            let color = tokens.get(name).copied().unwrap_or_default();
            if colours == Colours::Full { color } else { nearest(color) }
        };
        let base =
            Style::new().with_foreground(color("foreground")).with_background(color("background"));
        let names = ["accent", "primary", "warning", "success", "error", "secondary"];
        Self {
            look,
            colours,
            base,
            faint: color("muted"),
            accent: color("accent"),
            good: color("success"),
            warning: color("warning"),
            bad: color("error"),
            curves: names.map(color),
        }
    }

    /// The next look that this terminal can have.
    #[must_use]
    pub fn next(&self) -> Self {
        let look = match self.look {
            Look::Terminal => Look::Dark,
            Look::Dark => Look::Light,
            Look::Light => Look::Terminal,
        };
        Self::new(look, self.colours)
    }

    /// The colours where nothing is written.
    pub fn base(&self) -> Style {
        self.base
    }

    /// How a piece of text looks. Everything that matters can be seen without colours too.
    pub fn style(&self, ink: Ink) -> AttributedStyle {
        let colored = |color| AttributedStyle::from(self.base.with_foreground(color));
        let mut style = match ink {
            Ink::Faint => {
                let mut style = colored(self.faint);
                // The terminal has no colour for it that can be read everywhere.
                style.attributes.dim = self.look == Look::Terminal;
                style
            }
            Ink::Text | Ink::Strong => self.base.into(),
            Ink::Accent => colored(self.accent),
            Ink::Good => colored(self.good),
            Ink::Warning => colored(self.warning),
            Ink::Bad => colored(self.bad),
            Ink::Chosen => AttributedStyle {
                style: self.base,
                attributes: {
                    let mut a = TextAttributes::default();
                    a.reverse = true;
                    a
                },
            },
            Ink::Curve(number) => colored(self.curves[number % CURVES]),
        };
        style.style.bold = matches!(ink, Ink::Strong | Ink::Warning | Ink::Bad);
        style
    }

    /// Tells the terminal session whether it can send colours, and what it fills with.
    pub fn apply(&self, session: &mut Session) -> Result<(), Error> {
        let no_color = match self.colours {
            Colours::None => NoColorPreference::Enabled,
            _ => NoColorPreference::Disabled,
        };
        session.set_color_policy(ColorPolicy::new().with_no_color(no_color))?;
        // The inks have only colours that the terminal knows. With another depth, Termite would
        // change the colours below an image, take that for something that covers it, and never
        // send it.
        session.set_color_depth(ColorDepth::TrueColor)?;
        let base = self.base;
        session.set_theme(termite::Theme::new(base, base, base, base))
    }
}

#[cfg(test)]
mod tests {
    use termite::contrast::{known_rgb, ratio};

    use super::*;

    #[test]
    fn the_terminal_says_how_many_colours_it_has() {
        let detect = |variables: &[(&str, &str)]| {
            Colours::from_variables(|name| {
                let found = variables.iter().find(|(other, _)| *other == name);
                found.map(|(_, value)| (*value).to_owned())
            })
        };
        assert_eq!(detect(&[("NO_COLOR", "1"), ("COLORTERM", "truecolor")]), Colours::None);
        assert_eq!(detect(&[("COLORTERM", "truecolor"), ("NO_COLOR", "")]), Colours::Full);
        assert_eq!(detect(&[("TERM", "xterm-kitty")]), Colours::Full);
        if !cfg!(windows) {
            assert_eq!(detect(&[("TERM", "xterm-256color")]), Colours::Many);
            assert_eq!(detect(&[("TERM", "linux")]), Colours::Few);
            assert_eq!(detect(&[("TERM", "vt100")]), Colours::None);
            assert_eq!(detect(&[]), Colours::Few);
        }
    }

    #[test]
    fn terminals_with_few_colours_keep_their_own() {
        let theme = Theme::new(Look::Light, Colours::Few);
        assert_eq!((theme.look, theme.next().look), (Look::Terminal, Look::Terminal));
        let theme = Theme::new(Look::Terminal, Colours::Many);
        let looks = [theme.next().look, theme.next().next().look, theme.next().next().next().look];
        assert_eq!(looks, [Look::Dark, Look::Light, Look::Terminal]);
    }

    /// The least contrast of WCAG for text is 4.5. With 256 colours each becomes the nearest.
    #[test]
    fn own_colours_can_be_read() {
        for colours in [Colours::Full, Colours::Many] {
            for look in [Look::Dark, Look::Light] {
                let theme = Theme::new(look, colours);
                let mut session =
                    Session::headless(termite::Size::new(1, 1), termite::Theme::default()).unwrap();
                theme.apply(&mut session).unwrap();
                let inks = [Ink::Text, Ink::Faint, Ink::Strong, Ink::Accent, Ink::Good];
                let inks = inks.into_iter().chain([Ink::Warning, Ink::Bad]);
                for ink in inks.chain((0..CURVES).map(Ink::Curve)) {
                    let mut paper = crate::paper::Paper::new(termite::Size::new(1, 1), &theme);
                    paper.text(0, 0, ink, "x");
                    session.submit(paper.node(1)).unwrap();
                    let style = session.draw().unwrap().cell(0, 0).unwrap().style();
                    let [text, ground] =
                        [style.foreground, style.background].map(|color| known_rgb(color).unwrap());
                    let ratio = ratio(text, ground);
                    assert!(ratio >= 4.5, "{look:?} {colours:?} {ink:?}: {ratio}");
                }
            }
        }
    }
}

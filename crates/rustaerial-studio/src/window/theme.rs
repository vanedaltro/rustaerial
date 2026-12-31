//! Light and dark.

use gpui::{App, Context, Hsla, Window, WindowAppearance, rgb};
use gpui_component::{ActiveTheme as _, Theme, ThemeMode};

use super::Studio;

/// The colours of curves, in the order in which they are given. People who see fewer colours
/// can tell neighbours apart, and all stand out from the background.
const LIGHT: [u32; 8] =
    [0x257de0, 0xf47230, 0x00b894, 0xf2a600, 0xee7fac, 0x008a17, 0x6a4ce2, 0xec4647];
const DARK: [u32; 8] =
    [0x338ced, 0xe76624, 0x00a888, 0xd28e05, 0xe24d8b, 0x0aac23, 0x9887ef, 0xeb6263];

pub(super) fn init(cx: &mut App) {
    Theme::sync_system_appearance(None, cx);
}

/// The colour of a curve.
pub(super) fn curve_color(number: usize, cx: &App) -> Hsla {
    let colors = if cx.theme().is_dark() { DARK } else { LIGHT };
    rgb(colors[number % colors.len()]).into()
}

impl Studio {
    pub(super) fn system_theme_changed(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if !self.has_own_theme {
            let is_dark = matches!(
                window.appearance(),
                WindowAppearance::Dark | WindowAppearance::VibrantDark
            );
            Theme::change(
                if is_dark { ThemeMode::Dark } else { ThemeMode::Light },
                Some(window),
                cx,
            );
        }
    }

    /// Changes between light and dark, whatever the system has.
    pub fn change_theme(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.has_own_theme = true;
        let mode = if cx.theme().is_dark() { ThemeMode::Light } else { ThemeMode::Dark };
        Theme::change(mode, Some(window), cx);
        cx.notify();
    }
}

//! Apple-inspired dark/light color themes, reverse-order touch hit-map, and reusable 2D widgets.

use crate::fb::{Canvas, FontSize, Rect, TextAlign};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Theme {
    pub dark_mode: bool,
    pub bg: u32,
    pub topbar_bg: u32,
    pub nav_bg: u32,
    pub card_bg: u32,
    pub card_alt_bg: u32,
    pub border: u32,
    pub text: u32,
    pub text_muted: u32,
    pub accent: u32,
    pub accent_soft: u32,
    pub accent_text: u32,
    pub danger: u32,
    pub danger_soft: u32,
    pub warning: u32,
    pub warning_soft: u32,
    pub success: u32,
    pub success_soft: u32,
    pub info: u32,
    pub btn_bg: u32,
    pub btn_active: u32,
    pub pill_bg: u32,
    pub modal_backdrop: u32,
}

impl Theme {
    pub const fn dark() -> Self {
        Self {
            dark_mode: true,
            bg: 0xff0b_0d11,
            topbar_bg: 0xff12_151c,
            nav_bg: 0xff0f_1218,
            card_bg: 0xff16_1a23,
            card_alt_bg: 0xff1f_2533,
            border: 0xff27_3042,
            text: 0xfff5_f7fa,
            text_muted: 0xff8e_9aaf,
            accent: 0xff0a_84ff,
            accent_soft: 0xff13_294b,
            accent_text: 0xffff_ffff,
            danger: 0xffff_453a,
            danger_soft: 0xff3b_161a,
            warning: 0xffff_9f0a,
            warning_soft: 0xff3a_260b,
            success: 0xff30_d158,
            success_soft: 0xff12_3320,
            info: 0xff64_d2ff,
            btn_bg: 0xff23_2a38,
            btn_active: 0xff0a_84ff,
            pill_bg: 0xff1c_2230,
            modal_backdrop: 0xc404_060a,
        }
    }

    pub const fn light() -> Self {
        Self {
            dark_mode: false,
            bg: 0xfff2_f2f7,
            topbar_bg: 0xffff_ffff,
            nav_bg: 0xfff8_f9fb,
            card_bg: 0xffff_ffff,
            card_alt_bg: 0xffe9_edf2,
            border: 0xffd5_dce6,
            text: 0xff11_1827,
            text_muted: 0xff64_748b,
            accent: 0xff00_7aff,
            accent_soft: 0xffdf_eeff,
            accent_text: 0xffff_ffff,
            danger: 0xffff_3b30,
            danger_soft: 0xfffd_e4e4,
            warning: 0xffff_9500,
            warning_soft: 0xfffe_f0d6,
            success: 0xff24_8a3d,
            success_soft: 0xffdf_f5e5,
            info: 0xff02_84c7,
            btn_bg: 0xffe5_e9f0,
            btn_active: 0xff00_7aff,
            pill_bg: 0xffee_f2f7,
            modal_backdrop: 0xa80f_172a,
        }
    }

    pub const fn for_dark(dark_mode: bool) -> Self {
        if dark_mode {
            Self::dark()
        } else {
            Self::light()
        }
    }
}

#[derive(Debug, Clone)]
pub struct HitTarget<A> {
    pub rect: Rect,
    pub action: A,
}

/// Ordered list of interactive screen regions tested back-to-front so modals win.
#[derive(Debug, Clone)]
pub struct HitMap<A> {
    targets: Vec<HitTarget<A>>,
}

impl<A> Default for HitMap<A> {
    fn default() -> Self {
        Self {
            targets: Vec::new(),
        }
    }
}

impl<A> HitMap<A> {
    pub fn clear(&mut self) {
        self.targets.clear();
    }

    pub fn push(&mut self, rect: Rect, action: A) {
        self.targets.push(HitTarget { rect, action });
    }

    pub fn hit_test(&self, x: i32, y: i32) -> Option<&A> {
        self.targets
            .iter()
            .rev()
            .find(|t| t.rect.contains(x, y))
            .map(|t| &t.action)
    }

    pub fn find_rect<F>(&self, pred: F) -> Option<Rect>
    where
        F: Fn(&A) -> bool,
    {
        self.targets
            .iter()
            .rev()
            .find(|t| pred(&t.action))
            .map(|t| t.rect)
    }

    pub fn targets(&self) -> &[HitTarget<A>] {
        &self.targets
    }
}

pub fn draw_card(c: &mut Canvas, rect: Rect, radius: u32, bg: u32, border: u32) {
    c.fill_rounded_rect(rect, radius, bg);
    c.stroke_rounded_rect(rect, radius, 1, border);
}

/// Circular color swatch with a 1 px contrast outline so light spools stay visible
/// on Light Mode and dark spools stay visible on Dark Mode.
pub fn draw_swatch_circle(c: &mut Canvas, cx: i32, cy: i32, radius: i32, fill: u32, border: u32) {
    c.draw_circle_filled(cx, cy, radius + 1, border);
    c.draw_circle_filled(cx, cy, radius, fill);
}

/// Rounded rectangular color swatch with a 1 px contrast outline.
pub fn draw_swatch_rounded(c: &mut Canvas, rect: Rect, radius: u32, fill: u32, border: u32) {
    c.fill_rounded_rect(rect, radius, fill);
    c.stroke_rounded_rect(rect, radius, 1, border);
}

#[allow(clippy::too_many_arguments)]
pub fn draw_button(
    c: &mut Canvas,
    rect: Rect,
    label: &str,
    scale: u32,
    bg: u32,
    fg: u32,
    border: Option<u32>,
) {
    draw_button_sized(c, rect, label, FontSize::from_scale(scale.max(1)), bg, fg, border);
}

#[allow(clippy::too_many_arguments)]
pub fn draw_button_sized(
    c: &mut Canvas,
    rect: Rect,
    label: &str,
    size: FontSize,
    bg: u32,
    fg: u32,
    border: Option<u32>,
) {
    let radius = (rect.h / 4).clamp(8, 12) as u32;
    c.fill_rounded_rect(rect, radius, bg);
    if let Some(b) = border {
        c.stroke_rounded_rect(rect, radius, 1, b);
    }
    c.draw_text_ellipsis_sized(rect, size, fg, TextAlign::Center, label);
}

pub fn draw_badge(c: &mut Canvas, rect: Rect, label: &str, bg: u32, fg: u32) {
    let r = (rect.h / 2).clamp(6, 16) as u32;
    c.fill_rounded_rect(rect, r, bg);
    let sz = if rect.h <= 22 {
        FontSize::Xs
    } else if rect.h <= 30 {
        FontSize::Sm
    } else {
        FontSize::Md
    };
    c.draw_text_ellipsis_sized(rect, sz, fg, TextAlign::Center, label);
}

pub fn draw_badge_outlined(
    c: &mut Canvas,
    rect: Rect,
    label: &str,
    bg: u32,
    fg: u32,
    border: u32,
) {
    let r = (rect.h / 2).clamp(6, 16) as u32;
    c.fill_rounded_rect(rect, r, bg);
    c.stroke_rounded_rect(rect, r, 1, border);
    let sz = if rect.h <= 22 {
        FontSize::Xs
    } else if rect.h <= 30 {
        FontSize::Sm
    } else {
        FontSize::Md
    };
    c.draw_text_ellipsis_sized(rect, sz, fg, TextAlign::Center, label);
}

pub fn draw_toggle(c: &mut Canvas, rect: Rect, on: bool, theme: &Theme) {
    let h = rect.h.min(28).max(20);
    let w = rect.w.min(50).max(38);
    let rx = rect.x + rect.w - w;
    let ry = rect.y + (rect.h - h) / 2;
    let pill = Rect::new(rx, ry, w, h);
    let r = (h / 2) as u32;
    let fill = if on { theme.success } else { theme.card_alt_bg };
    c.fill_rounded_rect(pill, r, fill);
    if !on {
        c.stroke_rounded_rect(pill, r, 1, theme.border);
    }
    let knob_r = (h / 2 - 3).max(4);
    let kx = if on { rx + w - h / 2 } else { rx + h / 2 };
    let ky = ry + h / 2;
    c.draw_circle_filled(kx, ky, knob_r, 0xffff_ffff);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavIcon {
    Home,
    Files,
    Filament,
    Settings,
}

/// Crisp geometric anti-aliased navigation icons centered at `(cx, cy)`.
pub fn draw_nav_icon(c: &mut Canvas, cx: i32, cy: i32, icon: NavIcon, argb: u32) {
    match icon {
        NavIcon::Home => {
            for row in 0..9i32 {
                c.fill_rect(
                    (cx - row).max(0) as u32,
                    (cy - 9 + row).max(0) as u32,
                    (row as u32) * 2 + 1,
                    1,
                    argb,
                );
            }
            c.fill_rounded_rect(Rect::new(cx - 7, cy, 15, 9), 2, argb);
            c.fill_rect((cx - 2).max(0) as u32, (cy + 3).max(0) as u32, 5, 6, 0x3800_0000);
        }
        NavIcon::Files => {
            c.fill_rounded_rect(Rect::new(cx - 9, cy - 8, 8, 4), 1, argb);
            c.fill_rounded_rect(Rect::new(cx - 9, cy - 5, 19, 13), 3, argb);
        }
        NavIcon::Filament => {
            c.draw_ring_arc(cx, cy, 9.0, 5.2, 0.0, 360.0, argb);
            c.draw_circle_filled(cx, cy, 2, argb);
        }
        NavIcon::Settings => {
            for (i, tx) in [-4i32, 4, -1].into_iter().enumerate() {
                let ry = cy - 6 + (i as i32) * 6;
                c.fill_rounded_rect(Rect::new(cx - 9, ry - 1, 19, 2), 1, argb);
                c.draw_circle_filled(cx + tx, ry, 3, argb);
            }
        }
    }
}

/// Crisp minimalist chamber-light icon centered at `(cx, cy)`.
pub fn draw_light_icon(c: &mut Canvas, cx: i32, cy: i32, on: bool, fg: u32) {
    if on {
        c.draw_circle_filled(cx, cy - 1, 5, fg);
    } else {
        c.draw_ring_arc(cx, cy - 1, 5.5, 3.8, 0.0, 360.0, fg);
    }
    c.fill_rounded_rect(Rect::new(cx - 3, cy + 5, 7, 2), 1, fg);
}

pub fn draw_signal_bars(
    c: &mut Canvas,
    x: i32,
    bottom_y: i32,
    bars: u8,
    active_argb: u32,
    inactive_argb: u32,
) {
    for i in 0..4u8 {
        let h = 4 + i32::from(i) * 4;
        let bx = x + i32::from(i) * 5;
        let by = bottom_y - h;
        let col = if i < bars {
            active_argb
        } else {
            inactive_argb
        };
        c.fill_rounded_rect(Rect::new(bx, by, 3, h), 1, col);
    }
}

pub fn format_duration(secs: u32) -> String {
    if secs >= 3600 {
        format!("{}h {:02}m", secs / 3600, (secs % 3600) / 60)
    } else if secs >= 60 {
        format!("{}m {:02}s", secs / 60, secs % 60)
    } else {
        format!("{secs}s")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn theme_hitmap_reverse_order_and_widgets_work() {
        let dark = Theme::for_dark(true);
        let light = Theme::for_dark(false);
        assert!(dark.dark_mode);
        assert!(!light.dark_mode);
        assert_ne!(dark.bg, light.bg);
        assert_ne!(dark.accent_soft, light.accent_soft);

        let mut hm = HitMap::default();
        hm.push(Rect::new(0, 0, 100, 100), "bg");
        hm.push(Rect::new(20, 20, 40, 40), "modal");
        assert_eq!(hm.hit_test(30, 30), Some(&"modal"));
        assert_eq!(hm.hit_test(5, 5), Some(&"bg"));
        assert_eq!(hm.find_rect(|a| *a == "modal"), Some(Rect::new(20, 20, 40, 40)));
        assert_eq!(hm.targets().len(), 2);
        hm.clear();
        assert!(hm.targets().is_empty());

        let mut c = Canvas::new_filled(180, 120, dark.bg);
        draw_card(&mut c, Rect::new(4, 4, 172, 112), 12, dark.card_bg, dark.border);
        draw_swatch_circle(&mut c, 40, 40, 8, 0xffff_ffff, light.border);
        draw_swatch_rounded(&mut c, Rect::new(60, 26, 40, 16), 6, 0xff18_181b, dark.border);
        draw_button(
            &mut c,
            Rect::new(10, 10, 80, 32),
            "Button",
            1,
            dark.accent,
            dark.accent_text,
            None,
        );
        draw_badge(&mut c, Rect::new(100, 10, 56, 20), "OK", dark.success, dark.accent_text);
        draw_badge_outlined(
            &mut c,
            Rect::new(100, 34, 68, 24),
            "READY",
            dark.accent_soft,
            dark.accent,
            dark.accent,
        );
        draw_toggle(&mut c, Rect::new(100, 62, 54, 26), true, &dark);
        draw_toggle(&mut c, Rect::new(100, 90, 54, 26), false, &light);
        draw_signal_bars(&mut c, 10, 110, 3, dark.success, dark.text_muted);
        draw_light_icon(&mut c, 46, 102, true, dark.warning);
        draw_light_icon(&mut c, 64, 102, false, dark.text_muted);
        for (idx, icon) in [
            NavIcon::Home,
            NavIcon::Files,
            NavIcon::Filament,
            NavIcon::Settings,
        ]
        .into_iter()
        .enumerate()
        {
            draw_nav_icon(&mut c, 20 + (idx as i32) * 24, 68, icon, dark.text);
        }

        assert_eq!(format_duration(45), "45s");
        assert_eq!(format_duration(125), "2m 05s");
        assert_eq!(format_duration(3725), "1h 02m");
    }
}

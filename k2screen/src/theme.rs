//! Dark/light color themes, reverse-order touch hit-map, and reusable 2D widgets.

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
    pub accent_text: u32,
    pub danger: u32,
    pub warning: u32,
    pub success: u32,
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
            bg: 0xff0d_1117,
            topbar_bg: 0xff15_1b23,
            nav_bg: 0xff12_1720,
            card_bg: 0xff18_202b,
            card_alt_bg: 0xff21_2b38,
            border: 0xff2d_394a,
            text: 0xfff1_f5f9,
            text_muted: 0xff94_a3b8,
            accent: 0xff38_bdf8,
            accent_text: 0xff09_111a,
            danger: 0xffdc_2626,
            warning: 0xfff5_9e0b,
            success: 0xff22_c55e,
            info: 0xff3b_82f6,
            btn_bg: 0xff23_2e3c,
            btn_active: 0xff1d_4ed8,
            pill_bg: 0xff1e_293b,
            modal_backdrop: 0xb804_070c,
        }
    }

    pub const fn light() -> Self {
        Self {
            dark_mode: false,
            bg: 0xfff1_f5f9,
            topbar_bg: 0xffff_ffff,
            nav_bg: 0xffe2_e8f0,
            card_bg: 0xffff_ffff,
            card_alt_bg: 0xffe2_e8f0,
            border: 0xffcb_d5e1,
            text: 0xff0f_172a,
            text_muted: 0xff47_5569,
            accent: 0xff02_84c7,
            accent_text: 0xffff_ffff,
            danger: 0xffdc_2626,
            warning: 0xffd9_7706,
            success: 0xff16_a34a,
            info: 0xff25_63eb,
            btn_bg: 0xffcb_d5e1,
            btn_active: 0xff02_84c7,
            pill_bg: 0xffdb_eafe,
            modal_backdrop: 0xa00f_172a,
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
    c.fill_rounded_rect(rect, 8, bg);
    if let Some(b) = border {
        c.stroke_rounded_rect(rect, 8, 1, b);
    }
    c.draw_text_ellipsis(rect, scale, fg, TextAlign::Center, label);
}

pub fn draw_badge(c: &mut Canvas, rect: Rect, label: &str, bg: u32, fg: u32) {
    let r = (rect.h / 2).clamp(4, 12) as u32;
    c.fill_rounded_rect(rect, r, bg);
    let sz = if rect.h <= 28 {
        FontSize::Sm
    } else {
        FontSize::Md
    };
    c.draw_text_ellipsis_sized(rect, sz, fg, TextAlign::Center, label);
}

pub fn draw_toggle(c: &mut Canvas, rect: Rect, on: bool, theme: &Theme) {
    let h = rect.h.min(28).max(18);
    let w = rect.w.min(52).max(36);
    let rx = rect.x + rect.w - w;
    let ry = rect.y + (rect.h - h) / 2;
    let pill = Rect::new(rx, ry, w, h);
    let r = (h / 2) as u32;
    let fill = if on { theme.success } else { theme.card_alt_bg };
    c.fill_rounded_rect(pill, r, fill);
    c.stroke_rounded_rect(pill, r, 1, theme.border);
    let knob_r = (h / 2 - 3).max(4);
    let kx = if on { rx + w - h / 2 } else { rx + h / 2 };
    let ky = ry + h / 2;
    c.draw_circle_filled(kx, ky, knob_r, 0xffff_ffff);
}

#[allow(clippy::too_many_arguments)]
pub fn draw_temp_gauge(
    c: &mut Canvas,
    cx: i32,
    cy: i32,
    r: i32,
    thickness: i32,
    temp_c: f32,
    target_c: f32,
    max_scale_c: f32,
    accent: u32,
    theme: &Theme,
) {
    let inner = (r - thickness).max(1) as f32;
    c.draw_ring_arc(cx, cy, r as f32, inner, 0.0, 360.0, theme.card_alt_bg);
    let max_c = max_scale_c.max(50.0);
    let disp_c = (temp_c * 10.0).round() / 10.0;
    let sweep = ((disp_c / max_c).clamp(0.0, 1.0)) * 360.0;
    if sweep > 1.0 {
        let color = if target_c > 1.0 {
            accent
        } else if disp_c > 50.0 {
            theme.warning
        } else {
            theme.info
        };
        c.draw_ring_arc(cx, cy, r as f32, inner, 0.0, sweep, color);
    }
    let val_txt = format!("{temp_c:.0}°");
    let (tw, th) = Canvas::measure_text_sized(&val_txt, FontSize::Sm);
    c.draw_text_sized(
        cx - (tw as i32) / 2,
        cy - (th as i32) / 2,
        FontSize::Sm,
        theme.text,
        &val_txt,
    );
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavIcon {
    Home,
    Temps,
    Control,
    Files,
    Spool,
    Setup,
}

/// Crisp geometric anti-aliased navigation icons centered at `(cx, cy)`.
pub fn draw_nav_icon(c: &mut Canvas, cx: i32, cy: i32, icon: NavIcon, argb: u32) {
    match icon {
        NavIcon::Home => {
            // Simple house / printer frame silhouette
            for row in 0..8i32 {
                c.fill_rect(
                    (cx - row).max(0) as u32,
                    (cy - 8 + row).max(0) as u32,
                    (row as u32) * 2 + 1,
                    1,
                    argb,
                );
            }
            c.fill_rounded_rect(Rect::new(cx - 6, cy, 13, 8), 2, argb);
            c.fill_rect((cx - 2).max(0) as u32, (cy + 3).max(0) as u32, 5, 5, 0x3300_0000);
        }
        NavIcon::Temps => {
            // Thermometer bulb + vertical stem
            c.draw_circle_filled(cx, cy + 5, 4, argb);
            c.fill_rounded_rect(Rect::new(cx - 2, cy - 8, 5, 13), 2, argb);
        }
        NavIcon::Control => {
            // 4-way axis crosshair + center pip
            c.fill_rounded_rect(Rect::new(cx - 8, cy - 2, 17, 4), 2, argb);
            c.fill_rounded_rect(Rect::new(cx - 2, cy - 8, 4, 17), 2, argb);
        }
        NavIcon::Files => {
            // Folder outline
            c.fill_rounded_rect(Rect::new(cx - 8, cy - 7, 7, 4), 1, argb);
            c.fill_rounded_rect(Rect::new(cx - 8, cy - 4, 17, 12), 2, argb);
        }
        NavIcon::Spool => {
            // Filament spool ring + inner hub
            c.draw_ring_arc(cx, cy, 8.0, 4.5, 0.0, 360.0, argb);
            c.draw_circle_filled(cx, cy, 2, argb);
        }
        NavIcon::Setup => {
            // Precision sliders (3 horizontal tracks + thumbs)
            for (i, tx) in [-4i32, 3, -1].into_iter().enumerate() {
                let ry = cy - 5 + (i as i32) * 5;
                c.fill_rounded_rect(Rect::new(cx - 8, ry - 1, 17, 2), 1, argb);
                c.draw_circle_filled(cx + tx, ry, 2, argb);
            }
        }
    }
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
        let bx = x + i32::from(i) * 6;
        let by = bottom_y - h;
        let col = if i < bars {
            active_argb
        } else {
            inactive_argb
        };
        c.fill_rounded_rect(Rect::new(bx, by, 4, h), 1, col);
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

        let mut hm = HitMap::default();
        hm.push(Rect::new(0, 0, 100, 100), "bg");
        hm.push(Rect::new(20, 20, 40, 40), "modal");
        assert_eq!(hm.hit_test(30, 30), Some(&"modal"));
        assert_eq!(hm.hit_test(5, 5), Some(&"bg"));
        assert_eq!(hm.find_rect(|a| *a == "modal"), Some(Rect::new(20, 20, 40, 40)));
        assert_eq!(hm.targets().len(), 2);
        hm.clear();
        assert!(hm.targets().is_empty());

        let mut c = Canvas::new_filled(160, 120, dark.bg);
        draw_card(&mut c, Rect::new(4, 4, 152, 112), 10, dark.card_bg, dark.border);
        draw_button(&mut c, Rect::new(10, 10, 80, 32), "Button", 1, dark.accent, dark.accent_text, None);
        draw_badge(&mut c, Rect::new(100, 10, 50, 20), "OK", dark.success, dark.accent_text);
        draw_toggle(&mut c, Rect::new(100, 40, 50, 24), true, &dark);
        draw_toggle(&mut c, Rect::new(100, 70, 50, 24), false, &light);
        draw_temp_gauge(&mut c, 45, 78, 28, 6, 215.0, 220.0, 320.0, dark.warning, &dark);
        draw_signal_bars(&mut c, 10, 110, 3, dark.success, dark.text_muted);
        for (idx, icon) in [
            NavIcon::Home,
            NavIcon::Temps,
            NavIcon::Control,
            NavIcon::Files,
            NavIcon::Spool,
            NavIcon::Setup,
        ]
        .into_iter()
        .enumerate()
        {
            draw_nav_icon(&mut c, 20 + (idx as i32) * 24, 24, icon, dark.text);
        }

        assert_eq!(format_duration(45), "45s");
        assert_eq!(format_duration(125), "2m 05s");
        assert_eq!(format_duration(3725), "1h 02m");
    }
}

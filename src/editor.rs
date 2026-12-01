use crate::params::{
    EqModel, HighAttenFreq, HighFreq, LowFreq, Oversampling, PultecParams, Vt5HighBoostFreq,
    Vt5HighCutFreq, Vt5LowBoostFreq, Vt5LowCutFreq, Vt5MidCutFreq,
};
use nih_plug::params::persist::PersistentField;
use nih_plug::prelude::*;
use nih_plug_egui::egui::{
    self, Color32, ColorImage, CornerRadius, CursorIcon, FontFamily, FontId, Pos2, Rect, Sense,
    Stroke, StrokeKind, TextureHandle, TextureOptions, Vec2,
};
use nih_plug_egui::{create_egui_editor, EguiState};
use std::any::Any;
use std::f32::consts::PI;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex, Weak};
use std::time::{Duration, Instant};

pub const EDITOR_WIDTH: u32 = 900;
pub const EDITOR_HEIGHT: u32 = 390;

const VIRTUAL_W: f32 = 900.0;
const VIRTUAL_H: f32 = 390.0;
const MIN_SCALE: f32 = 0.75; // 675 x 292
const MAX_SCALE: f32 = 1.75; // 1575 x 682

const FACEPLATE_H: f32 = 344.0;
const STRIP_Y: f32 = 344.0;
const STRIP_H: f32 = 46.0;
const RACK_EAR_W: f32 = 36.0;

// Hardware Color Palette (Matte Slate-Blue Steel + Charcoal Utility Strip + Bakelite + Chrome)
const SILKSCREEN: Color32 = Color32::from_rgb(0xEB, 0xF1, 0xF5);
const SILKSCREEN_DIM: Color32 = Color32::from_rgb(0xC2, 0xD2, 0xDD);
const STRIP_BG: Color32 = Color32::from_rgb(0x1B, 0x1E, 0x23);
const STRIP_TOP_EDGE: Color32 = Color32::from_rgb(0x2F, 0x35, 0x3E);
const STRIP_TEXT: Color32 = Color32::from_rgb(0xE8, 0xEE, 0xF2);
const STRIP_MUTED: Color32 = Color32::from_rgb(0x95, 0xA2, 0xAE);

const BAKELITE_DARK: Color32 = Color32::from_rgb(0x12, 0x15, 0x19);
const BAKELITE_BODY: Color32 = Color32::from_rgb(0x1D, 0x21, 0x27);
const BAKELITE_CAP: Color32 = Color32::from_rgb(0x23, 0x28, 0x2F);
const BAKELITE_RIM_HI: Color32 = Color32::from_rgb(0x4E, 0x56, 0x62);
const BAKELITE_RIM_LO: Color32 = Color32::from_rgb(0x09, 0x0B, 0x0E);
const POINTER_WHITE: Color32 = Color32::from_rgb(0xF5, 0xF8, 0xFB);

const CHROME_HI: Color32 = Color32::from_rgb(0xEA, 0xF0, 0xF5);
const CHROME_MID: Color32 = Color32::from_rgb(0xB4, 0xBE, 0xC8);
const CHROME_LO: Color32 = Color32::from_rgb(0x5A, 0x64, 0x6E);

const RUBY_CORE: Color32 = Color32::from_rgb(0xFF, 0x4A, 0x58);
const RUBY_MID: Color32 = Color32::from_rgb(0xD8, 0x1B, 0x2E);
const RUBY_DEEP: Color32 = Color32::from_rgb(0x74, 0x0B, 0x16);
const RUBY_OFF_OUTER: Color32 = Color32::from_rgb(0x22, 0x09, 0x0D);
const RUBY_OFF_INNER: Color32 = Color32::from_rgb(0x36, 0x0F, 0x16);

// VT-5 Crimson Red Faceplate & Amber Pilot Lamp Palette
const VT5_SILK: Color32 = Color32::from_rgb(0xF6, 0xF0, 0xE8);
const VT5_SILK_DIM: Color32 = Color32::from_rgb(0xD8, 0xB8, 0xB4);
const AMBER_CORE: Color32 = Color32::from_rgb(0xFF, 0xE2, 0x7A);
const AMBER_MID: Color32 = Color32::from_rgb(0xFF, 0x9B, 0x1A);
const AMBER_DEEP: Color32 = Color32::from_rgb(0x9E, 0x42, 0x05);
const AMBER_OFF_OUTER: Color32 = Color32::from_rgb(0x28, 0x16, 0x08);
const AMBER_OFF_INNER: Color32 = Color32::from_rgb(0x46, 0x26, 0x0C);

/// Uniform `900 x 390` virtual-to-logical coordinate mapper with `0.5px`-quantized font sizing
/// to prevent `egui` font-atlas texture churn across continuous window resizes.
#[derive(Clone, Copy)]
struct Scaled {
    origin: Pos2,
    s: f32,
}

impl Scaled {
    #[inline]
    fn pt(&self, vx: f32, vy: f32) -> Pos2 {
        Pos2::new(self.origin.x + vx * self.s, self.origin.y + vy * self.s)
    }

    #[inline]
    fn rect(&self, x0: f32, y0: f32, x1: f32, y1: f32) -> Rect {
        Rect::from_min_max(self.pt(x0, y0), self.pt(x1, y1))
    }

    #[inline]
    fn rect_center_size(&self, cx: f32, cy: f32, w: f32, h: f32) -> Rect {
        Rect::from_center_size(self.pt(cx, cy), Vec2::new(w * self.s, h * self.s))
    }

    #[inline]
    fn px(&self, v: f32) -> f32 {
        v * self.s
    }

    #[inline]
    fn font_px(&self, v: f32) -> f32 {
        ((v * self.s * 2.0).round() * 0.5).max(6.0)
    }

    #[inline]
    fn cr(&self, v: f32) -> CornerRadius {
        let r = (v * self.s).round().clamp(0.0, 255.0) as u8;
        CornerRadius::same(r)
    }
}

fn set_param_value<P: Param>(setter: &ParamSetter, param: &P, val: P::Plain) {
    setter.begin_set_parameter(param);
    setter.set_parameter(param, val);
    setter.end_set_parameter(param);
}

fn reset_param<P: Param>(setter: &ParamSetter, param: &P) {
    set_param_value(setter, param, param.default_plain_value());
}

fn store_editor_size(editor_state: &Arc<EguiState>, w: u32, h: u32) {
    if let Ok(fresh) = Arc::try_unwrap(EguiState::from_size(w, h)) {
        PersistentField::set(editor_state, fresh);
    }
}

/// Requests a host resize ONLY on explicit grip drag (>= 4px & >= 40ms) or double-click snap.
/// Does NOT send `ViewportCommand::InnerSize` (incompatible with `egui-baseview` host framing).
fn apply_resize(
    editor_state: &Arc<EguiState>,
    gui_context: &Arc<Mutex<Option<Weak<dyn GuiContext>>>>,
    last_resize: &mut Option<Instant>,
    new_w: u32,
    new_h: u32,
    force_snap: bool,
) {
    let old_size = editor_state.size();
    if (new_w, new_h) == old_size {
        return;
    }
    if !force_snap {
        let delta_ok = (new_w as i32 - old_size.0 as i32).abs() >= 4
            || (new_h as i32 - old_size.1 as i32).abs() >= 4;
        let time_ok = last_resize
            .map(|t| t.elapsed() >= Duration::from_millis(40))
            .unwrap_or(true);
        if !delta_ok || !time_ok {
            return;
        }
    }

    let maybe_ctx = gui_context
        .lock()
        .ok()
        .and_then(|g| g.as_ref().and_then(Weak::upgrade));
    let Some(gui_ctx) = maybe_ctx else {
        return;
    };

    store_editor_size(editor_state, new_w, new_h);
    if gui_ctx.request_resize() {
        *last_resize = Some(Instant::now());
    } else {
        store_editor_size(editor_state, old_size.0, old_size.1);
    }
}

struct WindowCloseGuard {
    _inner: Box<dyn Any + Send>,
    gui_context: Arc<Mutex<Option<Weak<dyn GuiContext>>>>,
}

impl Drop for WindowCloseGuard {
    fn drop(&mut self) {
        if let Ok(mut guard) = self.gui_context.lock() {
            *guard = None;
        }
    }
}

struct ResizableEguiEditor {
    inner: Box<dyn Editor>,
    gui_context: Arc<Mutex<Option<Weak<dyn GuiContext>>>>,
}

impl Editor for ResizableEguiEditor {
    fn spawn(
        &self,
        parent: ParentWindowHandle,
        context: Arc<dyn GuiContext>,
    ) -> Box<dyn Any + Send> {
        if let Ok(mut guard) = self.gui_context.lock() {
            *guard = Some(Arc::downgrade(&context));
        }
        let inner_handle = self.inner.spawn(parent, context);
        Box::new(WindowCloseGuard {
            _inner: inner_handle,
            gui_context: self.gui_context.clone(),
        })
    }

    fn size(&self) -> (u32, u32) {
        self.inner.size()
    }

    fn set_scale_factor(&self, factor: f32) -> bool {
        self.inner.set_scale_factor(factor)
    }

    fn param_value_changed(&self, id: &str, normalized_value: f32) {
        self.inner.param_value_changed(id, normalized_value);
    }

    fn param_modulation_changed(&self, id: &str, modulation_offset: f32) {
        self.inner.param_modulation_changed(id, modulation_offset);
    }

    fn param_values_changed(&self) {
        self.inner.param_values_changed();
    }
}

struct EditorState {
    params: Arc<PultecParams>,
    jewel_level: Arc<AtomicF32>,
    editor_state: Arc<EguiState>,
    gui_context: Arc<Mutex<Option<Weak<dyn GuiContext>>>>,
    last_resize: Option<Instant>,
    tube_glow: f32,
    faceplate_tex: Option<TextureHandle>,
    vt5_faceplate_tex: Option<TextureHandle>,
}

/// Deterministic fast integer hash returning `[-1.0, 1.0]` for one-time brushed/mottled steel synthesis.
#[inline]
fn hash_noise(x: u32, y: u32) -> f32 {
    let mut h = x.wrapping_mul(374_761_393).wrapping_add(y.wrapping_mul(668_265_263));
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    h ^= h >> 16;
    ((h & 0xFFFF) as f32 / 32_767.5) - 1.0
}

/// Builds the one-time cached matte powder-coated slate-blue steel faceplate texture (`#3B617A` -> `#315167`).
fn build_faceplate_texture(ctx: &egui::Context) -> TextureHandle {
    const W: usize = 450;
    const H: usize = 172;
    let mut rgba = vec![0u8; W * H * 4];

    for y in 0..H {
        let vy = y as f32 / (H - 1) as f32;
        // Smooth vertical studio lighting gradient: #3B617A (top) -> #315167 (bottom).
        let base_r = 59.0 + (49.0 - 59.0) * vy;
        let base_g = 97.0 + (81.0 - 97.0) * vy;
        let base_b = 122.0 + (103.0 - 122.0) * vy;

        // Subtle horizontal brushed-steel row streak.
        let row_streak = hash_noise(7, y as u32) * 1.45;

        for x in 0..W {
            let vx = x as f32 / (W - 1) as f32;

            // Soft edge vignette & slight center sheen across the rack panel.
            let dx = (vx - 0.5) * 2.0;
            let dy = (vy - 0.35) * 2.0;
            let vignette = -((dx * dx * 0.65 + dy * dy * 0.45).min(1.0)) * 5.2;

            // Low-frequency mottled powder-coat variation (block-interpolated) + fine micro-grain.
            let bx = (x / 6) as u32;
            let by = (y / 6) as u32;
            let mottle = (hash_noise(bx, by)
                + hash_noise(bx + 1, by)
                + hash_noise(bx, by + 1)
                + hash_noise(bx + 1, by + 1))
                * 0.65;
            let brushed = hash_noise((x / 3) as u32, y as u32) * 1.15;
            let grain = hash_noise(x as u32, y as u32) * 1.9;

            let delta = vignette + row_streak + mottle + brushed + grain;
            let idx = (y * W + x) * 4;
            rgba[idx] = (base_r + delta * 0.85).clamp(0.0, 255.0) as u8;
            rgba[idx + 1] = (base_g + delta * 0.95).clamp(0.0, 255.0) as u8;
            rgba[idx + 2] = (base_b + delta * 1.05).clamp(0.0, 255.0) as u8;
            rgba[idx + 3] = 255;
        }
    }

    let image = ColorImage::from_rgba_unmultiplied([W, H], &rgba);
    ctx.load_texture("qivi_freetec_faceplate_steel", image, TextureOptions::LINEAR)
}

/// Builds the one-time cached anodized Crimson Red D.W. Fearn VT-5 faceplate texture.
fn build_vt5_faceplate_texture(ctx: &egui::Context) -> TextureHandle {
    const W: usize = 450;
    const H: usize = 172;
    let mut rgba = vec![0u8; W * H * 4];

    for y in 0..H {
        let vy = y as f32 / (H - 1) as f32;
        // Deep anodized crimson red vertical studio gradient: rgb(142,22,32) -> rgb(104,15,23).
        let base_r = 142.0 + (104.0 - 142.0) * vy;
        let base_g = 22.0 + (15.0 - 22.0) * vy;
        let base_b = 32.0 + (23.0 - 32.0) * vy;

        let row_streak = hash_noise(19, y as u32) * 1.45;

        for x in 0..W {
            let vx = x as f32 / (W - 1) as f32;

            // Subtle anodized center sheen + soft rack edge vignette.
            let dx = (vx - 0.5) * 2.0;
            let dy = (vy - 0.35) * 2.0;
            let sheen = ((1.0 - (dx * dx * 0.55 + dy * dy * 0.45)).max(0.0)) * 6.0;
            let vignette = -((dx * dx * 0.65 + dy * dy * 0.45).min(1.0)) * 7.5;

            let bx = (x / 6) as u32;
            let by = (y / 6) as u32;
            let mottle = (hash_noise(bx + 31, by + 17)
                + hash_noise(bx + 32, by + 17)
                + hash_noise(bx + 31, by + 18)
                + hash_noise(bx + 32, by + 18))
                * 0.55;
            let brushed = hash_noise((x / 3) as u32 + 11, y as u32) * 1.1;
            let grain = hash_noise(x as u32 + 5, y as u32 + 3) * 1.6;

            let delta = sheen + vignette + row_streak + mottle + brushed + grain;
            let idx = (y * W + x) * 4;
            rgba[idx] = (base_r + delta * 1.10).clamp(0.0, 255.0) as u8;
            rgba[idx + 1] = (base_g + delta * 0.35).clamp(0.0, 255.0) as u8;
            rgba[idx + 2] = (base_b + delta * 0.42).clamp(0.0, 255.0) as u8;
            rgba[idx + 3] = 255;
        }
    }

    let image = ColorImage::from_rgba_unmultiplied([W, H], &rgba);
    ctx.load_texture("qivi_freetec_faceplate_vt5_crimson", image, TextureOptions::LINEAR)
}

pub fn create(
    params: Arc<PultecParams>,
    jewel_level: Arc<AtomicF32>,
    editor_state: Arc<EguiState>,
) -> Option<Box<dyn Editor>> {
    // Normalize any legacy persisted size to locked 900:390 aspect ratio within 0.75x..1.75x.
    let (w, h) = editor_state.size();
    let target_aspect = VIRTUAL_W / VIRTUAL_H;
    let valid_dims = (675..=1575).contains(&w)
        && (292..=682).contains(&h)
        && ((w as f32 / h as f32) - target_aspect).abs() <= 0.025;
    if !valid_dims {
        store_editor_size(&editor_state, EDITOR_WIDTH, EDITOR_HEIGHT);
    }

    let gui_context: Arc<Mutex<Option<Weak<dyn GuiContext>>>> = Arc::new(Mutex::new(None));
    let state = EditorState {
        params,
        jewel_level,
        editor_state: editor_state.clone(),
        gui_context: gui_context.clone(),
        last_resize: None,
        tube_glow: 0.0,
        faceplate_tex: None,
        vt5_faceplate_tex: None,
    };

    let inner = create_egui_editor(
        editor_state,
        state,
        |ctx, state| {
            state.faceplate_tex = Some(build_faceplate_texture(ctx));
            state.vt5_faceplate_tex = Some(build_vt5_faceplate_texture(ctx));
        },
        |ctx, setter, state| {
            // Smooth incandescent jewel pilot lamp ballistics (~25ms attack, ~180ms decay).
            let dt = ctx.input(|i| i.stable_dt).clamp(0.001, 0.1);
            let power_on = state.params.power.value();
            let raw_lvl = state.jewel_level.load(Ordering::Relaxed);
            let safe_lvl = if raw_lvl.is_finite() { raw_lvl } else { 0.0 };
            let target_glow = if power_on {
                (0.32 + 0.68 * (safe_lvl * 1.45).min(1.0)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let tau = if target_glow > state.tube_glow {
                0.025
            } else {
                0.180
            };
            let alpha = 1.0 - (-dt / tau).exp();
            state.tube_glow += (target_glow - state.tube_glow) * alpha;
            if !state.tube_glow.is_finite() {
                state.tube_glow = 0.0;
            }

            // Smart idle repaint hygiene: 30 FPS during jewel animation or drag, 5 Hz audio poll
            // while powered on & idle (~83% fewer wakeups), and 0 FPS when powered off & settled.
            let glow_animating = (target_glow - state.tube_glow).abs() > 0.002;
            if state.editor_state.is_open() {
                if glow_animating || ctx.dragged_id().is_some() {
                    ctx.request_repaint_after(Duration::from_millis(33));
                } else if power_on {
                    ctx.request_repaint_after(Duration::from_millis(200));
                }
            }

            // Always read current model directly every frame (never cache stale model state).
            let active_model = state.params.model.value();
            let active_tex = match active_model {
                EqModel::Eqp1a => state
                    .faceplate_tex
                    .get_or_insert_with(|| build_faceplate_texture(ctx))
                    .clone(),
                EqModel::Vt5 => state
                    .vt5_faceplate_tex
                    .get_or_insert_with(|| build_vt5_faceplate_texture(ctx))
                    .clone(),
            };

            egui::CentralPanel::default()
                .frame(egui::Frame::NONE)
                .show(ctx, |ui| {
                    let full_rect = ui.max_rect();
                    let _ = ui.allocate_rect(full_rect, Sense::hover());
                    let painter = ui.painter_at(full_rect);

                    let s = (full_rect.width() / VIRTUAL_W).max(0.5);
                    let sc = Scaled {
                        origin: full_rect.min,
                        s,
                    };

                    match active_model {
                        EqModel::Eqp1a => draw_eqp1a_faceplate(
                            ui,
                            &painter,
                            setter,
                            state,
                            &sc,
                            full_rect,
                            &active_tex,
                            power_on,
                        ),
                        EqModel::Vt5 => draw_vt5_faceplate(
                            ui,
                            &painter,
                            setter,
                            state,
                            &sc,
                            full_rect,
                            &active_tex,
                            power_on,
                        ),
                    }

                    // Bottom Dark Charcoal Utility Strip (y = 344..390) + Resize Grip (shared).
                    draw_charcoal_utility_strip(
                        ui,
                        &painter,
                        setter,
                        state,
                        &sc,
                        full_rect,
                        active_model,
                    );
                    draw_resize_grip(ui, ctx, &painter, state, &sc, full_rect);
                });
        },
    )?;

    Some(Box::new(ResizableEguiEditor { inner, gui_context }))
}

/// Renders the matte Slate-Blue EQP-1A upper faceplate and all EQP-1A hardware controls.
#[allow(clippy::too_many_arguments)]
fn draw_eqp1a_faceplate(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    state: &EditorState,
    sc: &Scaled,
    full_rect: Rect,
    tex: &TextureHandle,
    power_on: bool,
) {
    // 1. Matte Slate-Blue Steel Upper Faceplate (y = 0..344) + Rack Ears + 4 Chrome Screws.
    draw_steel_faceplate(painter, sc, full_rect, tex);

    // 2. Left Column: Recessed Bat-Handle Toggle Switch with "IN" above (eq_in).
    draw_centered_label(painter, sc.pt(98.0, 134.0), "IN", sc.font_px(12.0), SILKSCREEN);
    draw_bat_toggle_switch(
        ui,
        painter,
        setter,
        &state.params.eq_in,
        sc,
        98.0,
        178.0,
        "eq_in_bat",
    );

    // 3. Top Row (y = 104): 4 Large Fluted Bakelite Knobs (Low BOOST/ATTEN, High BOOST/ATTEN).
    draw_fluted_bakelite_knob(
        ui,
        painter,
        setter,
        &state.params.low_boost,
        sc,
        212.0,
        104.0,
        33.5,
        Some(("BOOST", 30.0)),
        true,
        false,
        "low_boost",
    );
    draw_fluted_bakelite_knob(
        ui,
        painter,
        setter,
        &state.params.low_atten,
        sc,
        352.0,
        104.0,
        33.5,
        Some(("ATTEN", 30.0)),
        true,
        false,
        "low_atten",
    );
    draw_fluted_bakelite_knob(
        ui,
        painter,
        setter,
        &state.params.high_boost,
        sc,
        508.0,
        104.0,
        33.5,
        Some(("BOOST", 30.0)),
        true,
        false,
        "high_boost",
    );
    draw_fluted_bakelite_knob(
        ui,
        painter,
        setter,
        &state.params.high_atten,
        sc,
        648.0,
        104.0,
        33.5,
        Some(("ATTEN", 30.0)),
        true,
        false,
        "high_atten",
    );

    // 4. Bottom Row (y = 246): CPS Chicken-Head, BANDWIDTH Fluted Bakelite Knob, KCS Chicken-Head.
    draw_chicken_head_switch(
        ui,
        painter,
        setter,
        &state.params.low_freq,
        sc,
        282.0,
        246.0,
        23.0,
        40.5,
        &[
            (LowFreq::Hz20, "20", -54.0),
            (LowFreq::Hz30, "30", -18.0),
            (LowFreq::Hz60, "60", 18.0),
            (LowFreq::Hz100, "100", 54.0),
        ],
        "cps_switch",
    );
    draw_centered_label(painter, sc.pt(282.0, 290.0), "CPS", sc.font_px(10.5), SILKSCREEN);
    draw_centered_label(
        painter,
        sc.pt(282.0, 314.0),
        "LOW FREQUENCY",
        sc.font_px(11.0),
        SILKSCREEN,
    );

    draw_fluted_bakelite_knob(
        ui,
        painter,
        setter,
        &state.params.bandwidth,
        sc,
        430.0,
        246.0,
        33.5,
        None,
        false,
        true,
        "bandwidth",
    );
    draw_centered_label(painter, sc.pt(376.0, 294.0), "SHARP", sc.font_px(9.5), SILKSCREEN);
    draw_centered_label(painter, sc.pt(484.0, 294.0), "BROAD", sc.font_px(9.5), SILKSCREEN);
    draw_centered_label(
        painter,
        sc.pt(430.0, 314.0),
        "BANDWIDTH",
        sc.font_px(11.0),
        SILKSCREEN,
    );

    draw_chicken_head_switch(
        ui,
        painter,
        setter,
        &state.params.high_freq,
        sc,
        578.0,
        246.0,
        23.0,
        41.0,
        &[
            (HighFreq::Khz3, "3", -108.0),
            (HighFreq::Khz4, "4", -72.0),
            (HighFreq::Khz5, "5", -36.0),
            (HighFreq::Khz8, "8", 0.0),
            (HighFreq::Khz10, "10", 36.0),
            (HighFreq::Khz12, "12", 72.0),
            (HighFreq::Khz16, "16", 108.0),
        ],
        "kcs_switch",
    );
    draw_centered_label(painter, sc.pt(578.0, 290.0), "KCS", sc.font_px(10.5), SILKSCREEN);
    draw_centered_label(
        painter,
        sc.pt(578.0, 314.0),
        "HIGH FREQUENCY",
        sc.font_px(11.0),
        SILKSCREEN,
    );

    // 5. Right Column (x = 776): ATTEN SEL Chicken-Head, Jewel Pilot Lamp, Power Toggle.
    draw_chicken_head_switch(
        ui,
        painter,
        setter,
        &state.params.high_atten_freq,
        sc,
        776.0,
        92.0,
        20.0,
        35.5,
        &[
            (HighAttenFreq::Khz5, "5", -48.0),
            (HighAttenFreq::Khz10, "10", 0.0),
            (HighAttenFreq::Khz20, "20", 48.0),
        ],
        "atten_sel_switch",
    );
    draw_centered_label(
        painter,
        sc.pt(776.0, 134.0),
        "ATTEN SEL",
        sc.font_px(10.0),
        SILKSCREEN,
    );

    draw_jewel_pilot_lamp(painter, sc, 776.0, 186.0, power_on, state.tube_glow);

    draw_bat_toggle_switch(
        ui,
        painter,
        setter,
        &state.params.power,
        sc,
        776.0,
        270.0,
        "power_bat",
    );
    draw_centered_label(
        painter,
        sc.pt(776.0, 314.0),
        "POWER",
        sc.font_px(10.5),
        SILKSCREEN,
    );
}

/// Draws the matte slate-blue steel faceplate, machined bevels, rack ears with cutouts, and 4 slotted screws.
fn draw_steel_faceplate(
    painter: &egui::Painter,
    sc: &Scaled,
    full_rect: Rect,
    tex: &TextureHandle,
) {
    let plate_bottom = sc.pt(0.0, FACEPLATE_H).y;
    let plate_rect = Rect::from_min_max(full_rect.min, Pos2::new(full_rect.right(), plate_bottom));

    // Cached textured matte powder-coated steel background (zero per-frame allocations).
    painter.image(
        tex.id(),
        plate_rect,
        Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
        Color32::WHITE,
    );

    // Subtle left & right rack ear depth tint + machined seam lines.
    let ear_tint = Color32::from_rgba_unmultiplied(8, 14, 20, 36);
    painter.rect_filled(sc.rect(0.0, 0.0, RACK_EAR_W, FACEPLATE_H), CornerRadius::ZERO, ear_tint);
    painter.rect_filled(
        sc.rect(VIRTUAL_W - RACK_EAR_W, 0.0, VIRTUAL_W, FACEPLATE_H),
        CornerRadius::ZERO,
        ear_tint,
    );

    // Rack ear machined grooves (dark line + subtle steel highlight).
    for ear_x in [RACK_EAR_W, VIRTUAL_W - RACK_EAR_W] {
        painter.line_segment(
            [sc.pt(ear_x, 0.0), sc.pt(ear_x, FACEPLATE_H)],
            Stroke::new(sc.px(1.2), Color32::from_rgba_unmultiplied(8, 14, 20, 120)),
        );
        let hi_x = if ear_x < 100.0 { ear_x + 1.2 } else { ear_x - 1.2 };
        painter.line_segment(
            [sc.pt(hi_x, 0.0), sc.pt(hi_x, FACEPLATE_H)],
            Stroke::new(sc.px(0.9), Color32::from_rgba_unmultiplied(210, 232, 245, 42)),
        );
    }

    // Semicircular rack-mount cutouts on the far left and far right ears.
    for cy in [58.0_f32, 286.0_f32] {
        draw_rack_ear_cutout(painter, sc, true, cy);
        draw_rack_ear_cutout(painter, sc, false, cy);
    }

    // Top machined edge highlight & bottom machined edge shadow.
    painter.line_segment(
        [Pos2::new(full_rect.left(), full_rect.top() + sc.px(0.8)), Pos2::new(full_rect.right(), full_rect.top() + sc.px(0.8))],
        Stroke::new(sc.px(1.6), Color32::from_rgba_unmultiplied(220, 238, 248, 62)),
    );
    painter.line_segment(
        [Pos2::new(full_rect.left(), full_rect.top() + sc.px(2.4)), Pos2::new(full_rect.right(), full_rect.top() + sc.px(2.4))],
        Stroke::new(sc.px(1.0), Color32::from_rgba_unmultiplied(180, 212, 230, 24)),
    );
    painter.line_segment(
        [Pos2::new(full_rect.left(), plate_bottom - sc.px(1.2)), Pos2::new(full_rect.right(), plate_bottom - sc.px(1.2))],
        Stroke::new(sc.px(2.2), Color32::from_rgba_unmultiplied(6, 10, 14, 155)),
    );

    // 4 slotted chrome flathead screws near inner faceplate corners.
    draw_chrome_screw(painter, sc, 56.0, 20.0, -28.0);
    draw_chrome_screw(painter, sc, 844.0, 20.0, 36.0);
    draw_chrome_screw(painter, sc, 56.0, 324.0, 22.0);
    draw_chrome_screw(painter, sc, 844.0, 324.0, -41.0);
}

fn draw_rack_ear_cutout(painter: &egui::Painter, sc: &Scaled, is_left: bool, vcy: f32) {
    let slot_w = 18.0_f32;
    let slot_h = 20.0_f32;
    let r = sc.px(slot_h * 0.5);
    let (x0, x1, cap_x) = if is_left {
        (0.0, slot_w - slot_h * 0.5, slot_w - slot_h * 0.5)
    } else {
        (VIRTUAL_W - (slot_w - slot_h * 0.5), VIRTUAL_W, VIRTUAL_W - (slot_w - slot_h * 0.5))
    };

    let cutout_col = Color32::from_rgb(0x0B, 0x0E, 0x12);
    let bevel_hi = Color32::from_rgba_unmultiplied(210, 230, 244, 48);
    let bevel_lo = Color32::from_rgba_unmultiplied(4, 7, 10, 150);

    // Outer recessed bevel ring on the inner semicircle + straight slot walls.
    let cap_c = sc.pt(cap_x, vcy);
    painter.circle_filled(cap_c + Vec2::new(0.0, sc.px(1.2)), r + sc.px(1.2), bevel_hi);
    painter.circle_filled(cap_c - Vec2::new(0.0, sc.px(1.0)), r + sc.px(1.0), bevel_lo);

    let bar_rect = sc.rect(x0, vcy - slot_h * 0.5, x1, vcy + slot_h * 0.5);
    painter.rect_filled(bar_rect, CornerRadius::ZERO, cutout_col);
    painter.circle_filled(cap_c, r, cutout_col);

    // Inner metallic lip accent.
    painter.line_segment(
        [sc.pt(x0, vcy + slot_h * 0.5 + 0.8), sc.pt(x1, vcy + slot_h * 0.5 + 0.8)],
        Stroke::new(sc.px(1.0), bevel_hi),
    );
    painter.line_segment(
        [sc.pt(x0, vcy - slot_h * 0.5 - 0.8), sc.pt(x1, vcy - slot_h * 0.5 - 0.8)],
        Stroke::new(sc.px(1.0), bevel_lo),
    );
}

fn draw_chrome_screw(painter: &egui::Painter, sc: &Scaled, vx: f32, vy: f32, slot_deg: f32) {
    let c = sc.pt(vx, vy);
    let r = sc.px(7.2);

    // Countersunk shadow well.
    painter.circle_filled(c, r + sc.px(1.5), Color32::from_rgba_unmultiplied(6, 10, 14, 150));
    painter.circle_stroke(
        c,
        r + sc.px(1.6),
        Stroke::new(sc.px(0.8), Color32::from_rgba_unmultiplied(210, 232, 245, 45)),
    );

    // Brushed chrome head with offset specular highlight.
    painter.circle_filled(c, r, CHROME_MID);
    painter.circle_filled(c - Vec2::new(sc.px(1.6), sc.px(1.8)), r * 0.68, CHROME_HI);
    painter.circle_stroke(c, r, Stroke::new(sc.px(1.0), CHROME_LO));

    // Machined flathead screwdriver slot.
    let rad = slot_deg.to_radians();
    let dir = Vec2::new(rad.cos(), rad.sin());
    let perp = Vec2::new(-dir.y, dir.x);
    let half_len = r * 0.82;
    painter.line_segment(
        [c - dir * half_len + perp * sc.px(0.8), c + dir * half_len + perp * sc.px(0.8)],
        Stroke::new(sc.px(0.8), Color32::from_rgba_unmultiplied(245, 250, 255, 130)),
    );
    painter.line_segment(
        [c - dir * half_len, c + dir * half_len],
        Stroke::new(sc.px(1.8), Color32::from_rgb(0x28, 0x30, 0x38)),
    );
}

/// Large 8-flute Bakelite rotary knob (no glowing rings).
/// Supports vertical drag, Shift fine-tune, scroll wheel, double-click reset, and hover/drag value readout.
#[allow(clippy::too_many_arguments)]
fn draw_fluted_bakelite_knob(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    param: &FloatParam,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    vr: f32,
    top_label: Option<(&str, f32)>,
    show_numerals: bool,
    is_bandwidth: bool,
    id_salt: &str,
) {
    let center = sc.pt(vx, vy);
    let radius = sc.px(vr);
    let hit_rect = Rect::from_center_size(center, Vec2::splat(sc.px(vr * 2.35)));
    let resp = ui.interact(hit_rect, ui.id().with(id_salt), Sense::click_and_drag());

    handle_continuous_knob_input(ui, &resp, setter, param, sc);

    let norm = param.modulated_normalized_value().clamp(0.0, 1.0);
    let start_angle = -PI * 0.5 - 2.356_194_5; // -135 deg from top
    let end_angle = -PI * 0.5 + 2.356_194_5; // +135 deg from top
    let val_angle = start_angle + norm * (end_angle - start_angle);

    // Optional uppercase label cleanly above the dial.
    if let Some((lbl, lbl_y)) = top_label {
        draw_centered_label(painter, sc.pt(vx, lbl_y), lbl, sc.font_px(11.5), SILKSCREEN);
    }

    // Radial 0..10 tick marks and numerals around the knob (no progress arc).
    let tick_inner = radius + sc.px(3.5);
    let tick_outer_maj = radius + sc.px(7.5);
    let tick_outer_min = radius + sc.px(5.8);
    let num_r = radius + sc.px(14.5);

    for i in 0..=10 {
        let frac = i as f32 / 10.0;
        let a = start_angle + frac * (end_angle - start_angle);
        let dir = Vec2::new(a.cos(), a.sin());
        let is_major = i % 2 == 0;
        let p0 = center + dir * tick_inner;
        let p1 = center + dir * if is_major { tick_outer_maj } else { tick_outer_min };
        painter.line_segment(
            [p0, p1],
            Stroke::new(
                sc.px(if is_major { 1.25 } else { 0.9 }),
                if is_major { SILKSCREEN } else { SILKSCREEN_DIM },
            ),
        );

        if show_numerals {
            let num_pos = center + dir * num_r;
            let text = i.to_string();
            draw_centered_label(painter, num_pos, &text, sc.font_px(9.0), SILKSCREEN);
        }
    }

    // Soft multi-layer hardware drop shadow cast onto slate-blue steel.
    painter.circle_filled(
        center + Vec2::new(sc.px(2.5), sc.px(5.0)),
        radius + sc.px(1.5),
        Color32::from_rgba_unmultiplied(4, 8, 12, 62),
    );
    painter.circle_filled(
        center + Vec2::new(sc.px(1.5), sc.px(3.0)),
        radius + sc.px(0.5),
        Color32::from_rgba_unmultiplied(4, 8, 12, 95),
    );

    // Outer Bakelite base skirt.
    painter.circle_filled(center, radius, BAKELITE_DARK);

    // 8 raised Bakelite lobes & 8 concave finger flutes (all strictly convex primitives).
    let lobe_ring_r = radius * 0.77;
    let lobe_r = radius * 0.245;
    for k in 0..8 {
        let a = val_angle + (k as f32 + 0.5) * (2.0 * PI / 8.0);
        let dir = Vec2::new(a.cos(), a.sin());
        let lp = center + dir * lobe_ring_r;
        // Directional studio key-light from top-left (-0.7, -0.7).
        let light = ((-dir.x * 0.707 - dir.y * 0.707) * 0.5 + 0.5).clamp(0.0, 1.0);
        let lobe_col = lerp_color(
            Color32::from_rgb(0x13, 0x16, 0x1B),
            Color32::from_rgb(0x34, 0x3B, 0x45),
            light,
        );
        painter.circle_filled(lp, lobe_r, lobe_col);
    }

    // 8 concave flute scallops carved into the perimeter between lobes.
    let flute_ring_r = radius * 0.96;
    let flute_r = radius * 0.21;
    for k in 0..8 {
        let a = val_angle + (k as f32) * (2.0 * PI / 8.0);
        let dir = Vec2::new(a.cos(), a.sin());
        let fp = center + dir * flute_ring_r;
        // Deep concave flute groove shadow.
        painter.circle_filled(fp, flute_r, Color32::from_rgb(0x0B, 0x0E, 0x12));
        // Subtle inner flute catch-light on the illuminated wall.
        let light = ((-dir.x * 0.707 - dir.y * 0.707) * 0.5 + 0.5).clamp(0.0, 1.0);
        if light > 0.35 {
            painter.circle_stroke(
                fp,
                flute_r,
                Stroke::new(
                    sc.px(0.8),
                    Color32::from_rgba_unmultiplied(150, 175, 195, ((light - 0.35) * 65.0) as u8),
                ),
            );
        }
    }

    // Subtle outer rim crispness on hover/drag.
    if resp.hovered() || resp.dragged() {
        painter.circle_stroke(
            center,
            radius + sc.px(0.6),
            Stroke::new(sc.px(1.0), Color32::from_rgba_unmultiplied(235, 241, 245, 75)),
        );
    }

    // Beveled Bakelite top cap (outer chamfer + satin black dome + subtle recessed center).
    let cap_r = radius * 0.70;
    painter.circle_filled(center, cap_r + sc.px(1.6), BAKELITE_RIM_LO);
    painter.circle_filled(
        center - Vec2::new(sc.px(0.8), sc.px(1.0)),
        cap_r + sc.px(0.6),
        BAKELITE_RIM_HI,
    );
    painter.circle_filled(center, cap_r, BAKELITE_CAP);
    painter.circle_filled(
        center - Vec2::new(sc.px(3.2), sc.px(3.6)),
        cap_r * 0.62,
        Color32::from_rgba_unmultiplied(255, 255, 255, 14),
    );
    painter.circle_filled(center, cap_r * 0.58, BAKELITE_BODY);
    painter.circle_stroke(
        center,
        cap_r * 0.58,
        Stroke::new(sc.px(0.8), Color32::from_rgba_unmultiplied(0, 0, 0, 115)),
    );

    // Crisp engraved white pointer line (recessed shadow + pure white fill).
    let p_dir = Vec2::new(val_angle.cos(), val_angle.sin());
    let p_start = center + p_dir * (cap_r * 0.24);
    let p_end = center + p_dir * (radius * 0.87);
    painter.line_segment(
        [p_start + Vec2::new(sc.px(0.8), sc.px(1.0)), p_end + Vec2::new(sc.px(0.8), sc.px(1.0))],
        Stroke::new(sc.px(3.2), Color32::from_rgba_unmultiplied(0, 0, 0, 175)),
    );
    painter.line_segment([p_start, p_end], Stroke::new(sc.px(2.4), POINTER_WHITE));

    // Compact numeric readout shown ONLY while hovering or dragging.
    if resp.hovered() || resp.dragged() {
        let val = param.value();
        let readout = if is_bandwidth {
            if val <= 0.05 {
                "SHARP (0.0)".to_string()
            } else if val >= 9.95 {
                "BROAD (10.0)".to_string()
            } else {
                format!("{val:.1}")
            }
        } else {
            format!("{val:.1}")
        };
        let tip_y = if is_bandwidth {
            center.y - radius - sc.px(16.0)
        } else {
            center.y + radius + sc.px(14.0)
        };
        draw_hover_value_badge(painter, sc, Pos2::new(center.x, tip_y), &readout);
    }
}

/// Shared continuous knob input handler: vertical drag, Shift fine-tune, scroll wheel, double-click reset.
fn handle_continuous_knob_input(
    ui: &egui::Ui,
    resp: &egui::Response,
    setter: &ParamSetter,
    param: &FloatParam,
    sc: &Scaled,
) {
    if resp.double_clicked() {
        reset_param(setter, param);
        return;
    }

    if resp.drag_started() {
        setter.begin_set_parameter(param);
    }
    if resp.dragged() {
        let fine = ui.input(|i| i.modifiers.shift);
        let sensitivity = if fine { 0.00045 } else { 0.0045 };
        let delta = -resp.drag_delta().y / sc.s * sensitivity;
        if delta.abs() > 0.0 {
            let next = (param.modulated_normalized_value() + delta).clamp(0.0, 1.0);
            setter.set_parameter_normalized(param, next);
        }
    }
    if resp.drag_stopped() {
        setter.end_set_parameter(param);
    }

    if resp.hovered() && !resp.dragged() {
        let scroll = ui.input(|i| {
            if i.raw_scroll_delta.y.abs() > 0.0 {
                i.raw_scroll_delta.y
            } else {
                i.smooth_scroll_delta.y
            }
        });
        if scroll.abs() > 0.0 {
            let fine = ui.input(|i| i.modifiers.shift);
            let scale = if fine { 0.00005 } else { 0.00025 };
            let delta = (scroll * scale).clamp(-0.05, 0.05);
            let next = (param.modulated_normalized_value() + delta).clamp(0.0, 1.0);
            setter.begin_set_parameter(param);
            setter.set_parameter_normalized(param, next);
            setter.end_set_parameter(param);
        }
    }
}

/// Black Bakelite chicken-head pointer rotary switch for `CPS`, `KCS`, and `ATTEN SEL`.
/// Supports vertical drag, scroll wheel, double-click reset, and direct click on frequency labels.
#[allow(clippy::too_many_arguments)]
fn draw_chicken_head_switch<E>(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    param: &EnumParam<E>,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    vr: f32,
    vr_label: f32,
    steps: &[(E, &str, f32)],
    id_salt: &str,
) where
    E: Enum + Copy + PartialEq + 'static,
{
    if steps.is_empty() {
        return;
    }
    let n = steps.len();
    let current = param.value();
    let current_idx = steps.iter().position(|(v, _, _)| *v == current).unwrap_or(0);
    let center = sc.pt(vx, vy);
    let radius = sc.px(vr);

    // Rotary body interaction: drag, wheel, double-click reset.
    let dial_hit = Rect::from_center_size(center, Vec2::splat(sc.px(vr * 2.4)));
    let dial_id = ui.id().with(id_salt);
    let dial_resp = ui.interact(dial_hit, dial_id, Sense::click_and_drag());

    if dial_resp.double_clicked() {
        reset_param(setter, param);
    } else {
        if dial_resp.drag_started() {
            ui.data_mut(|d| d.insert_temp(dial_id.with("acc"), 0.0_f32));
        }
        if dial_resp.dragged() {
            let mut acc = ui.data_mut(|d| d.get_temp::<f32>(dial_id.with("acc")).unwrap_or(0.0));
            acc += -dial_resp.drag_delta().y / sc.px(18.0).max(1.0);
            let mut idx = current_idx;
            while acc >= 1.0 {
                idx = (idx + 1).min(n - 1);
                acc -= 1.0;
            }
            while acc <= -1.0 {
                idx = idx.saturating_sub(1);
                acc += 1.0;
            }
            ui.data_mut(|d| d.insert_temp(dial_id.with("acc"), acc));
            if idx != current_idx {
                if let Some((target_val, _, _)) = steps.get(idx) {
                    set_param_value(setter, param, *target_val);
                }
            }
        }
        if dial_resp.hovered() {
            let scroll = ui.input(|i| {
                if i.raw_scroll_delta.y.abs() > 0.0 {
                    i.raw_scroll_delta.y
                } else {
                    i.smooth_scroll_delta.y
                }
            });
            if scroll.abs() > 0.0 {
                let wheel_key = dial_id.with("wheel_acc");
                let mut w_acc = ui.data_mut(|d| d.get_temp::<f32>(wheel_key).unwrap_or(0.0));
                w_acc += scroll;
                let mut next_idx = current_idx;
                if w_acc >= 16.0 {
                    next_idx = (current_idx + 1).min(n - 1);
                    w_acc = 0.0;
                } else if w_acc <= -16.0 {
                    next_idx = current_idx.saturating_sub(1);
                    w_acc = 0.0;
                }
                ui.data_mut(|d| d.insert_temp(wheel_key, w_acc));
                if next_idx != current_idx {
                    if let Some((target_val, _, _)) = steps.get(next_idx) {
                        set_param_value(setter, param, *target_val);
                    }
                }
            }
        }
    }

    // Radial tick marks & directly clickable silkscreen frequency labels.
    for (idx, (val, lbl, deg)) in steps.iter().enumerate() {
        let angle = -PI * 0.5 + deg.to_radians();
        let dir = Vec2::new(angle.cos(), angle.sin());
        let is_active = idx == current_idx;

        let p0 = center + dir * (radius + sc.px(2.5));
        let p1 = center + dir * (radius + sc.px(6.5));
        painter.line_segment(
            [p0, p1],
            Stroke::new(
                sc.px(if is_active { 1.6 } else { 1.1 }),
                if is_active { POINTER_WHITE } else { SILKSCREEN_DIM },
            ),
        );

        let lbl_pos = center + dir * sc.px(vr_label);
        let lbl_rect = Rect::from_center_size(lbl_pos, Vec2::new(sc.px(26.0), sc.px(18.0)));
        let lbl_resp = ui.interact(
            lbl_rect,
            ui.id().with((id_salt, "lbl", *lbl)),
            Sense::click(),
        );
        if lbl_resp.clicked() {
            set_param_value(setter, param, *val);
        } else if lbl_resp.double_clicked() {
            reset_param(setter, param);
        }

        let lbl_col = if is_active || lbl_resp.hovered() {
            POINTER_WHITE
        } else {
            SILKSCREEN
        };
        draw_centered_label(
            painter,
            lbl_pos,
            lbl,
            sc.font_px(if is_active { 10.5 } else { 9.8 }),
            lbl_col,
        );
    }

    // Recessed circular mounting nut base under the chicken-head pointer.
    let base_r = radius * 0.72;
    painter.circle_filled(
        center + Vec2::new(sc.px(1.5), sc.px(3.0)),
        base_r + sc.px(1.0),
        Color32::from_rgba_unmultiplied(4, 8, 12, 95),
    );
    painter.circle_filled(center, base_r, Color32::from_rgb(0x16, 0x1A, 0x20));
    painter.circle_stroke(
        center,
        base_r,
        Stroke::new(sc.px(1.0), Color32::from_rgb(0x3D, 0x46, 0x52)),
    );

    // Rotated black Bakelite chicken-head pointer (strictly convex quads + circles).
    let active_deg = steps.get(current_idx).map_or(0.0, |(_, _, d)| *d);
    let angle = -PI * 0.5 + active_deg.to_radians();
    let dir = Vec2::new(angle.cos(), angle.sin());
    let perp = Vec2::new(-dir.y, dir.x);

    let nose_tip = radius * 1.18;
    let tail_back = -radius * 0.76;
    let mid_half_w = radius * 0.34;
    let tail_half_w = radius * 0.28;
    let nose_half_w = radius * 0.11;

    let make_body_quad = |offset: Vec2| -> Vec<Pos2> {
        vec![
            center + offset + dir * tail_back - perp * tail_half_w,
            center + offset + dir * (radius * 0.10) - perp * mid_half_w,
            center + offset + dir * nose_tip - perp * nose_half_w,
            center + offset + dir * nose_tip + perp * nose_half_w,
            center + offset + dir * (radius * 0.10) + perp * mid_half_w,
            center + offset + dir * tail_back + perp * tail_half_w,
        ]
    };

    // Soft cast shadow under the chicken-head body.
    let shadow_off = Vec2::new(sc.px(2.4), sc.px(4.0));
    painter.add(egui::Shape::convex_polygon(
        make_body_quad(shadow_off),
        Color32::from_rgba_unmultiplied(4, 8, 12, 105),
        Stroke::NONE,
    ));

    // Main glossy black Bakelite pointer silhouette (strictly convex hexagon).
    painter.add(egui::Shape::convex_polygon(
        make_body_quad(Vec2::ZERO),
        BAKELITE_CAP,
        Stroke::new(
            sc.px(1.0),
            if dial_resp.hovered() || dial_resp.dragged() {
                Color32::from_rgb(0x6D, 0x79, 0x88)
            } else {
                BAKELITE_RIM_LO
            },
        ),
    ));

    // Raised tapered ridge along the spine of the chicken-head.
    let ridge_pts = vec![
        center + dir * (tail_back * 0.85) - perp * (tail_half_w * 0.52),
        center + dir * (nose_tip * 0.92) - perp * (nose_half_w * 0.55),
        center + dir * (nose_tip * 0.92) + perp * (nose_half_w * 0.55),
        center + dir * (tail_back * 0.85) + perp * (tail_half_w * 0.52),
    ];
    painter.add(egui::Shape::convex_polygon(
        ridge_pts,
        Color32::from_rgb(0x32, 0x38, 0x42),
        Stroke::NONE,
    ));

    // Crisp white pointer inlay on the nose + dark center set-screw cap.
    let ptr_start = center + dir * (radius * 0.24);
    let ptr_end = center + dir * (nose_tip * 0.93);
    painter.line_segment([ptr_start, ptr_end], Stroke::new(sc.px(2.1), POINTER_WHITE));
    painter.circle_filled(center, sc.px(3.2), BAKELITE_DARK);
    painter.circle_stroke(
        center,
        sc.px(3.2),
        Stroke::new(sc.px(0.8), Color32::from_rgb(0x46, 0x4F, 0x5B)),
    );
}

/// Recessed dark circular bezel housing a chrome/black bat-handle toggle switch (`eq_in` / `power`).
#[allow(clippy::too_many_arguments)]
fn draw_bat_toggle_switch(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    param: &BoolParam,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    id_salt: &str,
) {
    let center = sc.pt(vx, vy);
    let bezel_r = sc.px(21.0);
    let hit_rect = Rect::from_center_size(center, Vec2::splat(sc.px(48.0)));
    let resp = ui.interact(hit_rect, ui.id().with(id_salt), Sense::click());

    let is_up = param.value();
    if resp.double_clicked() {
        reset_param(setter, param);
    } else if resp.clicked() {
        set_param_value(setter, param, !is_up);
    }

    // Outer recessed circular dark bezel + machined metallic rim.
    painter.circle_filled(
        center + Vec2::new(sc.px(1.2), sc.px(2.4)),
        bezel_r + sc.px(1.2),
        Color32::from_rgba_unmultiplied(4, 8, 12, 110),
    );
    painter.circle_filled(center, bezel_r, Color32::from_rgb(0x16, 0x1A, 0x20));
    painter.circle_stroke(
        center,
        bezel_r,
        Stroke::new(
            sc.px(1.2),
            if resp.hovered() {
                Color32::from_rgb(0x6E, 0x7E, 0x8E)
            } else {
                Color32::from_rgb(0x36, 0x41, 0x4D)
            },
        ),
    );
    // Deep recessed circular well.
    painter.circle_filled(center, bezel_r * 0.78, Color32::from_rgb(0x0B, 0x0D, 0x11));

    // Chrome hexagonal mounting nut (strictly convex 6-gon).
    let hex_r = sc.px(11.0);
    let mut hex_pts = Vec::with_capacity(6);
    for k in 0..6 {
        let a = (k as f32) * (PI / 3.0) + PI / 6.0;
        hex_pts.push(center + Vec2::new(a.cos(), a.sin()) * hex_r);
    }
    painter.add(egui::Shape::convex_polygon(
        hex_pts,
        CHROME_MID,
        Stroke::new(sc.px(1.0), CHROME_LO),
    ));
    painter.circle_filled(center, sc.px(7.2), Color32::from_rgb(0x68, 0x72, 0x7D));
    painter.circle_filled(center, sc.px(5.2), Color32::from_rgb(0x14, 0x18, 0x1E));

    // Pivoting chrome/black bat handle (Up = true, Down = false).
    let dir_y = if is_up { -1.0_f32 } else { 1.0_f32 };
    let tip_c = center + Vec2::new(0.0, dir_y * sc.px(16.5));
    let base_w = sc.px(3.2);
    let tip_w = sc.px(6.0);

    // Cast shadow behind the bat lever.
    let sh_off = Vec2::new(sc.px(2.5), sc.px(3.0));
    let shadow_pts = vec![
        center + sh_off + Vec2::new(-base_w, 0.0),
        center + sh_off + Vec2::new(base_w, 0.0),
        tip_c + sh_off + Vec2::new(tip_w, 0.0),
        tip_c + sh_off + Vec2::new(-tip_w, 0.0),
    ];
    painter.add(egui::Shape::convex_polygon(
        shadow_pts,
        Color32::from_rgba_unmultiplied(0, 0, 0, 125),
        Stroke::NONE,
    ));
    painter.circle_filled(tip_c + sh_off, tip_w, Color32::from_rgba_unmultiplied(0, 0, 0, 125));

    // Tapered chrome stem + dark anodized bat sleeve.
    let stem_pts = vec![
        center + Vec2::new(-base_w, 0.0),
        center + Vec2::new(base_w, 0.0),
        tip_c + Vec2::new(tip_w, 0.0),
        tip_c + Vec2::new(-tip_w, 0.0),
    ];
    painter.add(egui::Shape::convex_polygon(
        stem_pts,
        Color32::from_rgb(0x28, 0x2E, 0x36),
        Stroke::new(sc.px(0.9), CHROME_LO),
    ));

    // Metallic highlight stripe down the bat shaft.
    let hi_pts = vec![
        center + Vec2::new(-base_w * 0.55, 0.0),
        center + Vec2::new(base_w * 0.15, 0.0),
        tip_c + Vec2::new(tip_w * 0.15, 0.0),
        tip_c + Vec2::new(-tip_w * 0.55, 0.0),
    ];
    painter.add(egui::Shape::convex_polygon(
        hi_pts,
        Color32::from_rgba_unmultiplied(220, 232, 242, 165),
        Stroke::NONE,
    ));

    // Rounded chrome/black bat tip cap with specular highlight.
    painter.circle_filled(tip_c, tip_w, Color32::from_rgb(0x20, 0x25, 0x2C));
    painter.circle_stroke(tip_c, tip_w, Stroke::new(sc.px(1.0), CHROME_MID));
    painter.circle_filled(
        tip_c + Vec2::new(-sc.px(1.8), -sc.px(1.8)),
        sc.px(2.1),
        Color32::from_rgba_unmultiplied(240, 246, 252, 195),
    );
}

/// Faceted glowing crimson-red jewel pilot lamp in a stepped chrome bezel (dark unlit glass when `power == false`).
fn draw_jewel_pilot_lamp(
    painter: &egui::Painter,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    power_on: bool,
    tube_glow: f32,
) {
    let c = sc.pt(vx, vy);
    let glass_r = sc.px(16.5);
    let bezel_r = sc.px(22.5);
    let glow = if power_on { tube_glow.clamp(0.0, 1.0) } else { 0.0 };

    // Soft crimson ambient bloom cast onto the steel faceplate when powered.
    if glow > 0.01 {
        painter.circle_filled(
            c,
            bezel_r + sc.px(14.0),
            Color32::from_rgba_unmultiplied(225, 28, 46, (glow * 36.0) as u8),
        );
        painter.circle_filled(
            c,
            bezel_r + sc.px(6.0),
            Color32::from_rgba_unmultiplied(245, 42, 60, (glow * 64.0) as u8),
        );
    }

    // Stepped machined chrome bezel.
    painter.circle_filled(
        c + Vec2::new(sc.px(1.5), sc.px(3.0)),
        bezel_r + sc.px(0.8),
        Color32::from_rgba_unmultiplied(4, 8, 12, 130),
    );
    painter.circle_filled(c, bezel_r, CHROME_LO);
    painter.circle_filled(c - Vec2::new(sc.px(0.8), sc.px(0.9)), bezel_r - sc.px(1.0), CHROME_MID);
    painter.circle_filled(c - Vec2::new(sc.px(1.8), sc.px(2.0)), bezel_r * 0.84, CHROME_HI);
    painter.circle_filled(c, glass_r + sc.px(2.6), Color32::from_rgb(0x3B, 0x43, 0x4D));
    painter.circle_filled(c, glass_r + sc.px(1.2), Color32::from_rgb(0x11, 0x14, 0x18));

    // Glass dome base.
    let (outer_col, mid_col, core_col) = if !power_on {
        (RUBY_OFF_OUTER, RUBY_OFF_INNER, Color32::from_rgb(0x46, 0x14, 0x1C))
    } else {
        (
            lerp_color(RUBY_DEEP, RUBY_MID, 0.35 + 0.65 * glow),
            lerp_color(RUBY_MID, RUBY_CORE, 0.25 + 0.75 * glow),
            lerp_color(RUBY_CORE, Color32::from_rgb(0xFF, 0xB8, 0xBE), glow * 0.72),
        )
    };
    painter.circle_filled(c, glass_r, outer_col);

    // 8 radial faceted jewel wedges (strictly convex triangles alternating bright/dark ruby).
    let inner_r = glass_r * 0.44;
    for k in 0..8 {
        let a0 = (k as f32) * (PI / 4.0);
        let a1 = a0 + PI / 4.0;
        let a_mid = 0.5 * (a0 + a1);
        let light = ((-a_mid.cos() * 0.707 - a_mid.sin() * 0.707) * 0.5 + 0.5).clamp(0.0, 1.0);
        let facet_col = if !power_on {
            if k % 2 == 0 {
                Color32::from_rgba_unmultiplied(70, 18, 26, (40.0 + light * 55.0) as u8)
            } else {
                Color32::from_rgba_unmultiplied(12, 4, 6, 90)
            }
        } else if k % 2 == 0 {
            Color32::from_rgba_unmultiplied(255, 130, 145, (30.0 + light * glow * 105.0) as u8)
        } else {
            Color32::from_rgba_unmultiplied(110, 8, 18, (85.0 - light * 40.0) as u8)
        };
        let tri = vec![
            c + Vec2::new(a0.cos(), a0.sin()) * inner_r,
            c + Vec2::new(a0.cos(), a0.sin()) * glass_r,
            c + Vec2::new(a1.cos(), a1.sin()) * glass_r,
            c + Vec2::new(a1.cos(), a1.sin()) * inner_r,
        ];
        painter.add(egui::Shape::convex_polygon(
            tri,
            facet_col,
            Stroke::new(sc.px(0.5), Color32::from_rgba_unmultiplied(20, 4, 6, 70)),
        ));
    }

    // Center octagonal table facet + glowing filament core + crisp glass specular glint.
    painter.circle_filled(c, glass_r * 0.56, mid_col);
    painter.circle_filled(c, glass_r * 0.34, core_col);
    painter.circle_filled(
        c - Vec2::new(sc.px(4.8), sc.px(5.0)),
        sc.px(if power_on { 2.8 } else { 2.1 }),
        Color32::from_rgba_unmultiplied(
            255,
            245,
            246,
            if power_on { (130.0 + glow * 110.0) as u8 } else { 42 },
        ),
    );
}

/// Renders the anodized Crimson Red D.W. Fearn VT-5 faceplate and all VT-5 controls.
#[allow(clippy::too_many_arguments)]
fn draw_vt5_faceplate(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    state: &EditorState,
    sc: &Scaled,
    full_rect: Rect,
    tex: &TextureHandle,
    power_on: bool,
) {
    // 1. Anodized Crimson Red Upper Faceplate (y = 0..344) + Rack Ears + 4 Chrome Screws.
    draw_steel_faceplate(painter, sc, full_rect, tex);

    // Subtle engraved silkscreen hairlines separating the 5 passive bands from Master/Tube section.
    let vt5_divider = Color32::from_rgba_unmultiplied(246, 232, 224, 48);
    painter.line_segment(
        [sc.pt(68.0, 38.0), sc.pt(718.0, 38.0)],
        Stroke::new(sc.px(1.0), vt5_divider),
    );
    painter.line_segment(
        [sc.pt(732.0, 24.0), sc.pt(732.0, 320.0)],
        Stroke::new(sc.px(1.1), vt5_divider),
    );

    // Col 1 (x = 104): LOW CUT
    draw_centered_label(painter, sc.pt(104.0, 24.0), "LOW CUT", sc.font_px(11.0), VT5_SILK);
    draw_vt5_teardrop_selector(
        ui,
        painter,
        setter,
        &state.params.vt5_low_cut_freq,
        sc,
        104.0,
        104.0,
        21.0,
        38.0,
        &[
            (Vt5LowCutFreq::Hz30, "30", -60.0),
            (Vt5LowCutFreq::Hz40, "40", -20.0),
            (Vt5LowCutFreq::Hz100, "100", 20.0),
            (Vt5LowCutFreq::Hz400, "400", 60.0),
        ],
        "vt5_lcf",
    );
    draw_centered_label(painter, sc.pt(104.0, 148.0), "HZ", sc.font_px(9.0), VT5_SILK_DIM);
    draw_vt5_triangle_knob(
        ui,
        painter,
        setter,
        &state.params.vt5_low_cut,
        sc,
        104.0,
        242.0,
        26.5,
        12,
        &[(0.0, "0"), (1.0 / 3.0, "6"), (2.0 / 3.0, "12"), (1.0, "18")],
        |v| format!("-{v:.1} dB"),
        "vt5_lc",
    );
    draw_centered_label(painter, sc.pt(104.0, 304.0), "CUT", sc.font_px(10.5), VT5_SILK);

    // Col 2 (x = 218): LOW BOOST
    draw_centered_label(painter, sc.pt(218.0, 24.0), "LOW BOOST", sc.font_px(11.0), VT5_SILK);
    draw_vt5_teardrop_selector(
        ui,
        painter,
        setter,
        &state.params.vt5_low_boost_freq,
        sc,
        218.0,
        104.0,
        21.0,
        38.5,
        &[
            (Vt5LowBoostFreq::Hz20, "20", -80.0),
            (Vt5LowBoostFreq::Hz40, "40", -40.0),
            (Vt5LowBoostFreq::Hz60, "60", 0.0),
            (Vt5LowBoostFreq::Hz100, "100", 40.0),
            (Vt5LowBoostFreq::Hz140, "140", 80.0),
        ],
        "vt5_lbf",
    );
    draw_centered_label(painter, sc.pt(218.0, 148.0), "HZ", sc.font_px(9.0), VT5_SILK_DIM);
    draw_vt5_triangle_knob(
        ui,
        painter,
        setter,
        &state.params.vt5_low_boost,
        sc,
        218.0,
        242.0,
        26.5,
        16,
        &[(0.0, "0"), (0.25, "4"), (0.5, "8"), (0.75, "12"), (1.0, "16")],
        |v| format!("+{v:.1} dB"),
        "vt5_lb",
    );
    draw_centered_label(painter, sc.pt(218.0, 304.0), "BOOST", sc.font_px(10.5), VT5_SILK);

    // Col 3 (x = 334): MID CUT
    draw_centered_label(painter, sc.pt(334.0, 24.0), "MID CUT", sc.font_px(11.0), VT5_SILK);
    draw_vt5_teardrop_selector(
        ui,
        painter,
        setter,
        &state.params.vt5_mid_cut_freq,
        sc,
        334.0,
        104.0,
        21.0,
        39.5,
        &[
            (Vt5MidCutFreq::Hz200, "200", -100.0),
            (Vt5MidCutFreq::Hz300, "300", -60.0),
            (Vt5MidCutFreq::Hz400, "400", -20.0),
            (Vt5MidCutFreq::Hz500, "500", 20.0),
            (Vt5MidCutFreq::Hz600, "600", 60.0),
            (Vt5MidCutFreq::Hz700, "700", 100.0),
        ],
        "vt5_mcf",
    );
    draw_centered_label(painter, sc.pt(334.0, 148.0), "HZ", sc.font_px(9.0), VT5_SILK_DIM);
    draw_vt5_triangle_knob(
        ui,
        painter,
        setter,
        &state.params.vt5_mid_cut,
        sc,
        334.0,
        242.0,
        26.5,
        16,
        &[(0.0, "0"), (0.25, "4"), (0.5, "8"), (0.75, "12"), (1.0, "16")],
        |v| format!("-{v:.1} dB"),
        "vt5_mc",
    );
    draw_centered_label(painter, sc.pt(334.0, 304.0), "CUT", sc.font_px(10.5), VT5_SILK);

    // Col 4 (x = 454): HIGH BOOST
    draw_centered_label(painter, sc.pt(454.0, 24.0), "HIGH BOOST", sc.font_px(11.0), VT5_SILK);
    draw_vt5_teardrop_selector(
        ui,
        painter,
        setter,
        &state.params.vt5_high_boost_freq,
        sc,
        454.0,
        104.0,
        20.5,
        39.5,
        &[
            (Vt5HighBoostFreq::Khz1_5, "1.5", -115.5),
            (Vt5HighBoostFreq::Khz3, "3", -82.5),
            (Vt5HighBoostFreq::Khz4, "4", -49.5),
            (Vt5HighBoostFreq::Khz5, "5", -16.5),
            (Vt5HighBoostFreq::Khz8, "8", 16.5),
            (Vt5HighBoostFreq::Khz10, "10", 49.5),
            (Vt5HighBoostFreq::Khz12, "12", 82.5),
            (Vt5HighBoostFreq::Khz16, "16", 115.5),
        ],
        "vt5_hbf",
    );
    draw_centered_label(painter, sc.pt(454.0, 148.0), "KHZ", sc.font_px(9.0), VT5_SILK_DIM);
    draw_vt5_triangle_knob(
        ui,
        painter,
        setter,
        &state.params.vt5_high_boost,
        sc,
        454.0,
        242.0,
        26.5,
        14,
        &[
            (0.0, "0"),
            (4.0 / 14.0, "4"),
            (0.5, "7"),
            (10.0 / 14.0, "10"),
            (1.0, "14"),
        ],
        |v| format!("+{v:.1} dB"),
        "vt5_hb",
    );
    draw_centered_label(painter, sc.pt(454.0, 304.0), "BOOST", sc.font_px(10.5), VT5_SILK);

    // Col 5 (x = 564): HF Q & EQ IN/OUT
    draw_centered_label(painter, sc.pt(564.0, 24.0), "HF Q", sc.font_px(11.0), VT5_SILK);
    draw_vt5_triangle_knob(
        ui,
        painter,
        setter,
        &state.params.vt5_hf_q,
        sc,
        564.0,
        104.0,
        23.0,
        10,
        &[(0.0, "0.6"), (0.5, "1.1"), (1.0, "1.7")],
        |v| format!("Q {v:.2}"),
        "vt5_q",
    );
    draw_centered_label(painter, sc.pt(530.0, 148.0), "BROAD", sc.font_px(8.8), VT5_SILK_DIM);
    draw_centered_label(painter, sc.pt(598.0, 148.0), "SHARP", sc.font_px(8.8), VT5_SILK_DIM);

    draw_centered_label(painter, sc.pt(564.0, 204.0), "IN", sc.font_px(10.0), VT5_SILK);
    draw_bat_toggle_switch(
        ui,
        painter,
        setter,
        &state.params.eq_in,
        sc,
        564.0,
        242.0,
        "vt5_eq_in_bat",
    );
    draw_centered_label(painter, sc.pt(564.0, 280.0), "OUT", sc.font_px(10.0), VT5_SILK_DIM);
    draw_centered_label(painter, sc.pt(564.0, 304.0), "EQ", sc.font_px(10.5), VT5_SILK);

    // Col 6 (x = 674): HIGH CUT
    draw_centered_label(painter, sc.pt(674.0, 24.0), "HIGH CUT", sc.font_px(11.0), VT5_SILK);
    draw_vt5_teardrop_selector(
        ui,
        painter,
        setter,
        &state.params.vt5_high_cut_freq,
        sc,
        674.0,
        104.0,
        21.0,
        38.0,
        &[
            (Vt5HighCutFreq::Khz1_7, "1.7", -60.0),
            (Vt5HighCutFreq::Khz4, "4", -20.0),
            (Vt5HighCutFreq::Khz10, "10", 20.0),
            (Vt5HighCutFreq::Khz28, "28", 60.0),
        ],
        "vt5_hcf",
    );
    draw_centered_label(painter, sc.pt(674.0, 148.0), "KHZ", sc.font_px(9.0), VT5_SILK_DIM);
    draw_vt5_triangle_knob(
        ui,
        painter,
        setter,
        &state.params.vt5_high_cut,
        sc,
        674.0,
        242.0,
        26.5,
        14,
        &[
            (0.0, "0"),
            (4.0 / 14.0, "4"),
            (0.5, "7"),
            (10.0 / 14.0, "10"),
            (1.0, "14"),
        ],
        |v| format!("-{v:.1} dB"),
        "vt5_hc",
    );
    draw_centered_label(painter, sc.pt(674.0, 304.0), "CUT", sc.font_px(10.5), VT5_SILK);

    // Col 7 (x = 788): MASTER / TUBE SECTION
    draw_centered_label(painter, sc.pt(788.0, 24.0), "VT-5", sc.font_px(13.0), VT5_SILK);
    draw_amber_jewel_pilot_lamp(painter, sc, 788.0, 74.0, power_on, state.tube_glow);
    draw_centered_label(painter, sc.pt(788.0, 122.0), "INPUT LEVEL", sc.font_px(9.5), VT5_SILK);
    draw_vt5_triangle_knob(
        ui,
        painter,
        setter,
        &state.params.vt5_input_db,
        sc,
        788.0,
        174.0,
        23.0,
        12,
        &[(0.0, "-9"), (0.5, "0"), (1.0, "+9")],
        |v| format!("{v:+.1} dB"),
        "vt5_input_db",
    );
    draw_bat_toggle_switch(
        ui,
        painter,
        setter,
        &state.params.power,
        sc,
        788.0,
        274.0,
        "vt5_power_bat",
    );
    draw_centered_label(painter, sc.pt(788.0, 312.0), "POWER", sc.font_px(10.0), VT5_SILK);
}

/// D.W. Fearn VT-5 stepped teardrop selector switch with clickable radial frequency markings.
#[allow(clippy::too_many_arguments)]
fn draw_vt5_teardrop_selector<E>(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    param: &EnumParam<E>,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    vr: f32,
    vr_label: f32,
    steps: &[(E, &str, f32)],
    id_salt: &str,
) where
    E: Enum + Copy + PartialEq + 'static,
{
    if steps.is_empty() {
        return;
    }
    let n = steps.len();
    let current = param.value();
    let current_idx = steps.iter().position(|(v, _, _)| *v == current).unwrap_or(0);
    let center = sc.pt(vx, vy);
    let radius = sc.px(vr);

    let dial_hit = Rect::from_center_size(center, Vec2::splat(sc.px(vr * 2.4)));
    let dial_id = ui.id().with(id_salt);
    let dial_resp = ui.interact(dial_hit, dial_id, Sense::click_and_drag());

    if dial_resp.double_clicked() {
        reset_param(setter, param);
    } else {
        if dial_resp.drag_started() {
            ui.data_mut(|d| d.insert_temp(dial_id.with("acc"), 0.0_f32));
        }
        if dial_resp.dragged() {
            let mut acc = ui.data_mut(|d| d.get_temp::<f32>(dial_id.with("acc")).unwrap_or(0.0));
            acc += -dial_resp.drag_delta().y / sc.px(18.0).max(1.0);
            let mut idx = current_idx;
            while acc >= 1.0 {
                idx = (idx + 1).min(n - 1);
                acc -= 1.0;
            }
            while acc <= -1.0 {
                idx = idx.saturating_sub(1);
                acc += 1.0;
            }
            ui.data_mut(|d| d.insert_temp(dial_id.with("acc"), acc));
            if idx != current_idx {
                if let Some((target_val, _, _)) = steps.get(idx) {
                    set_param_value(setter, param, *target_val);
                }
            }
        }
        if dial_resp.hovered() {
            let scroll = ui.input(|i| {
                if i.raw_scroll_delta.y.abs() > 0.0 {
                    i.raw_scroll_delta.y
                } else {
                    i.smooth_scroll_delta.y
                }
            });
            if scroll.abs() > 0.0 {
                let wheel_key = dial_id.with("wheel_acc");
                let mut w_acc = ui.data_mut(|d| d.get_temp::<f32>(wheel_key).unwrap_or(0.0));
                w_acc += scroll;
                let mut next_idx = current_idx;
                if w_acc >= 16.0 {
                    next_idx = (current_idx + 1).min(n - 1);
                    w_acc = 0.0;
                } else if w_acc <= -16.0 {
                    next_idx = current_idx.saturating_sub(1);
                    w_acc = 0.0;
                }
                ui.data_mut(|d| d.insert_temp(wheel_key, w_acc));
                if next_idx != current_idx {
                    if let Some((target_val, _, _)) = steps.get(next_idx) {
                        set_param_value(setter, param, *target_val);
                    }
                }
            }
        }
    }

    // Radial ticks and clickable frequency labels around selector perimeter.
    for (idx, (val, lbl, deg)) in steps.iter().enumerate() {
        let angle = -PI * 0.5 + deg.to_radians();
        let dir = Vec2::new(angle.cos(), angle.sin());
        let is_active = idx == current_idx;

        let p0 = center + dir * (radius + sc.px(2.5));
        let p1 = center + dir * (radius + sc.px(6.5));
        painter.line_segment(
            [p0, p1],
            Stroke::new(
                sc.px(if is_active { 1.6 } else { 1.0 }),
                if is_active { POINTER_WHITE } else { VT5_SILK_DIM },
            ),
        );

        let lbl_pos = center + dir * sc.px(vr_label);
        let lbl_rect = Rect::from_center_size(lbl_pos, Vec2::new(sc.px(25.0), sc.px(16.0)));
        let lbl_resp = ui.interact(
            lbl_rect,
            ui.id().with((id_salt, "lbl", *lbl)),
            Sense::click(),
        );
        if lbl_resp.clicked() {
            set_param_value(setter, param, *val);
        } else if lbl_resp.double_clicked() {
            reset_param(setter, param);
        }

        let lbl_col = if is_active || lbl_resp.hovered() {
            POINTER_WHITE
        } else {
            VT5_SILK
        };
        draw_centered_label(
            painter,
            lbl_pos,
            lbl,
            sc.font_px(if is_active { 10.0 } else { 9.2 }),
            lbl_col,
        );
    }

    // Cast shadow & recessed satin black collar skirt.
    painter.circle_filled(
        center + Vec2::new(sc.px(1.8), sc.px(3.2)),
        radius * 0.88,
        Color32::from_rgba_unmultiplied(12, 2, 4, 115),
    );
    painter.circle_filled(center, radius * 0.86, Color32::from_rgb(0x16, 0x18, 0x1D));
    painter.circle_stroke(
        center,
        radius * 0.86,
        Stroke::new(
            sc.px(1.0),
            if dial_resp.hovered() || dial_resp.dragged() {
                Color32::from_rgb(0x72, 0x7A, 0x86)
            } else {
                Color32::from_rgb(0x36, 0x3C, 0x44)
            },
        ),
    );

    // Rotated gloss-black teardrop pointer (convex tapered body + brushed aluminum center inlay).
    let active_deg = steps.get(current_idx).map_or(0.0, |(_, _, d)| *d);
    let angle = -PI * 0.5 + active_deg.to_radians();
    let dir = Vec2::new(angle.cos(), angle.sin());
    let perp = Vec2::new(-dir.y, dir.x);

    let tip_r = radius * 1.15;
    let back_r = -radius * 0.66;
    let side_w = radius * 0.42;
    let back_w = radius * 0.28;
    let tip_w = radius * 0.08;

    let make_teardrop_poly = |off: Vec2| -> Vec<Pos2> {
        vec![
            center + off + dir * back_r - perp * back_w,
            center + off - perp * side_w,
            center + off + dir * (radius * 0.30) - perp * (side_w * 0.86),
            center + off + dir * tip_r - perp * tip_w,
            center + off + dir * tip_r + perp * tip_w,
            center + off + dir * (radius * 0.30) + perp * (side_w * 0.86),
            center + off + perp * side_w,
            center + off + dir * back_r + perp * back_w,
        ]
    };

    painter.add(egui::Shape::convex_polygon(
        make_teardrop_poly(Vec2::new(sc.px(2.2), sc.px(3.6))),
        Color32::from_rgba_unmultiplied(8, 2, 4, 120),
        Stroke::NONE,
    ));
    painter.add(egui::Shape::convex_polygon(
        make_teardrop_poly(Vec2::ZERO),
        BAKELITE_CAP,
        Stroke::new(sc.px(0.9), BAKELITE_RIM_LO),
    ));

    // Rounded satin hub + brushed silver center medallion + crisp white nose pointer.
    let hub_r = radius * 0.48;
    painter.circle_filled(center, hub_r, BAKELITE_BODY);
    painter.circle_stroke(center, hub_r, Stroke::new(sc.px(0.9), CHROME_LO));
    painter.circle_filled(center, hub_r * 0.56, CHROME_MID);
    painter.circle_filled(
        center - Vec2::new(sc.px(1.0), sc.px(1.0)),
        hub_r * 0.36,
        CHROME_HI,
    );
    painter.line_segment(
        [center + dir * (hub_r * 0.68), center + dir * (tip_r * 0.92)],
        Stroke::new(sc.px(2.1), POINTER_WHITE),
    );
}

/// D.W. Fearn VT-5 finely knurled rotary gain/Q knob with white pointer triangle & numeric readout.
#[allow(clippy::too_many_arguments)]
fn draw_vt5_triangle_knob<F>(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    param: &FloatParam,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    vr: f32,
    tick_steps: usize,
    numerals: &[(f32, &str)],
    format_val: F,
    id_salt: &str,
) where
    F: Fn(f32) -> String,
{
    let center = sc.pt(vx, vy);
    let radius = sc.px(vr);
    let hit_rect = Rect::from_center_size(center, Vec2::splat(sc.px(vr * 2.45)));
    let resp = ui.interact(hit_rect, ui.id().with(id_salt), Sense::click_and_drag());

    handle_continuous_knob_input(ui, &resp, setter, param, sc);

    let norm = param.modulated_normalized_value().clamp(0.0, 1.0);
    let start_angle = -PI * 0.5 - 2.356_194_5;
    let end_angle = -PI * 0.5 + 2.356_194_5;
    let val_angle = start_angle + norm * (end_angle - start_angle);

    // Radial scale ticks around perimeter.
    let tick_inner = radius + sc.px(3.0);
    let tick_outer_maj = radius + sc.px(7.0);
    let tick_outer_min = radius + sc.px(5.2);
    let steps = tick_steps.max(2);
    for i in 0..=steps {
        let frac = i as f32 / steps as f32;
        let a = start_angle + frac * (end_angle - start_angle);
        let dir = Vec2::new(a.cos(), a.sin());
        let is_major = i == 0 || i == steps || i % 2 == 0;
        painter.line_segment(
            [
                center + dir * tick_inner,
                center + dir * if is_major { tick_outer_maj } else { tick_outer_min },
            ],
            Stroke::new(
                sc.px(if is_major { 1.2 } else { 0.85 }),
                if is_major { VT5_SILK } else { VT5_SILK_DIM },
            ),
        );
    }

    // Silkscreen numeral labels placed cleanly outside major ticks.
    let num_r = radius + sc.px(13.5);
    for &(frac, lbl) in numerals {
        let a = start_angle + frac.clamp(0.0, 1.0) * (end_angle - start_angle);
        let pos = center + Vec2::new(a.cos(), a.sin()) * num_r;
        draw_centered_label(painter, pos, lbl, sc.font_px(8.8), VT5_SILK);
    }

    // Cast shadow onto anodized crimson aluminum.
    painter.circle_filled(
        center + Vec2::new(sc.px(2.4), sc.px(4.5)),
        radius + sc.px(1.2),
        Color32::from_rgba_unmultiplied(12, 2, 4, 90),
    );
    painter.circle_filled(
        center + Vec2::new(sc.px(1.4), sc.px(2.6)),
        radius + sc.px(0.4),
        Color32::from_rgba_unmultiplied(12, 2, 4, 120),
    );

    // Knurled cylindrical black aluminum body (24 radial perimeter ridges).
    painter.circle_filled(center, radius, BAKELITE_DARK);
    for k in 0..24 {
        let a = val_angle + (k as f32) * (2.0 * PI / 24.0);
        let dir = Vec2::new(a.cos(), a.sin());
        let light = ((-dir.x * 0.707 - dir.y * 0.707) * 0.5 + 0.5).clamp(0.0, 1.0);
        let tooth_col = lerp_color(
            Color32::from_rgb(0x11, 0x13, 0x17),
            Color32::from_rgb(0x45, 0x4C, 0x56),
            light,
        );
        painter.line_segment(
            [center + dir * (radius * 0.82), center + dir * (radius * 1.01)],
            Stroke::new(sc.px(1.5), tooth_col),
        );
    }

    if resp.hovered() || resp.dragged() {
        painter.circle_stroke(
            center,
            radius + sc.px(0.8),
            Stroke::new(sc.px(1.0), Color32::from_rgba_unmultiplied(246, 240, 232, 85)),
        );
    }

    // Beveled satin black face + subtle studio top-left highlight.
    let cap_r = radius * 0.80;
    painter.circle_filled(center, cap_r, BAKELITE_RIM_LO);
    painter.circle_filled(
        center - Vec2::new(sc.px(0.7), sc.px(0.8)),
        cap_r - sc.px(0.5),
        Color32::from_rgb(0x3B, 0x41, 0x4A),
    );
    painter.circle_filled(center, cap_r - sc.px(1.4), Color32::from_rgb(0x1A, 0x1E, 0x24));
    painter.circle_filled(
        center - Vec2::new(sc.px(2.4), sc.px(2.8)),
        cap_r * 0.62,
        Color32::from_rgba_unmultiplied(255, 255, 255, 12),
    );

    // Signature VT-5 white filled pointer triangle pointing outward to rim.
    let dir = Vec2::new(val_angle.cos(), val_angle.sin());
    let perp = Vec2::new(-dir.y, dir.x);
    let tri_base_r = cap_r * 0.28;
    let tri_tip_r = cap_r * 0.90;
    let half_base = cap_r * 0.22;
    let tri_pts = vec![
        center + dir * tri_tip_r,
        center + dir * tri_base_r - perp * half_base,
        center + dir * tri_base_r + perp * half_base,
    ];
    painter.add(egui::Shape::convex_polygon(
        tri_pts,
        POINTER_WHITE,
        Stroke::new(sc.px(0.6), Color32::from_rgba_unmultiplied(0, 0, 0, 140)),
    ));

    if resp.hovered() || resp.dragged() {
        let readout = format_val(param.value());
        draw_hover_value_badge(
            painter,
            sc,
            Pos2::new(center.x, center.y + radius + sc.px(15.0)),
            &readout,
        );
    }
}

/// Faceted warm-amber jewel pilot lamp for D.W. Fearn VT-5 mode (`power` / `tube_glow`).
fn draw_amber_jewel_pilot_lamp(
    painter: &egui::Painter,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    power_on: bool,
    tube_glow: f32,
) {
    let c = sc.pt(vx, vy);
    let glass_r = sc.px(14.0);
    let bezel_r = sc.px(19.5);
    let glow = if power_on { tube_glow.clamp(0.0, 1.0) } else { 0.0 };

    if glow > 0.01 {
        painter.circle_filled(
            c,
            bezel_r + sc.px(13.0),
            Color32::from_rgba_unmultiplied(255, 165, 32, (glow * 42.0) as u8),
        );
        painter.circle_filled(
            c,
            bezel_r + sc.px(5.5),
            Color32::from_rgba_unmultiplied(255, 196, 64, (glow * 72.0) as u8),
        );
    }

    painter.circle_filled(
        c + Vec2::new(sc.px(1.4), sc.px(2.8)),
        bezel_r + sc.px(0.8),
        Color32::from_rgba_unmultiplied(12, 2, 4, 130),
    );
    painter.circle_filled(c, bezel_r, CHROME_LO);
    painter.circle_filled(c - Vec2::new(sc.px(0.7), sc.px(0.8)), bezel_r - sc.px(1.0), CHROME_MID);
    painter.circle_filled(c - Vec2::new(sc.px(1.5), sc.px(1.7)), bezel_r * 0.84, CHROME_HI);
    painter.circle_filled(c, glass_r + sc.px(2.2), Color32::from_rgb(0x3B, 0x43, 0x4D));
    painter.circle_filled(c, glass_r + sc.px(1.0), Color32::from_rgb(0x11, 0x14, 0x18));

    let (outer_col, mid_col, core_col) = if !power_on {
        (AMBER_OFF_OUTER, AMBER_OFF_INNER, Color32::from_rgb(0x5A, 0x32, 0x10))
    } else {
        (
            lerp_color(AMBER_DEEP, AMBER_MID, 0.35 + 0.65 * glow),
            lerp_color(AMBER_MID, AMBER_CORE, 0.25 + 0.75 * glow),
            lerp_color(AMBER_CORE, Color32::from_rgb(0xFF, 0xFA, 0xDC), glow * 0.78),
        )
    };
    painter.circle_filled(c, glass_r, outer_col);

    let inner_r = glass_r * 0.44;
    for k in 0..8 {
        let a0 = (k as f32) * (PI / 4.0);
        let a1 = a0 + PI / 4.0;
        let a_mid = 0.5 * (a0 + a1);
        let light = ((-a_mid.cos() * 0.707 - a_mid.sin() * 0.707) * 0.5 + 0.5).clamp(0.0, 1.0);
        let facet_col = if !power_on {
            if k % 2 == 0 {
                Color32::from_rgba_unmultiplied(95, 55, 20, (40.0 + light * 50.0) as u8)
            } else {
                Color32::from_rgba_unmultiplied(16, 8, 4, 90)
            }
        } else if k % 2 == 0 {
            Color32::from_rgba_unmultiplied(255, 232, 130, (36.0 + light * glow * 110.0) as u8)
        } else {
            Color32::from_rgba_unmultiplied(150, 65, 6, (85.0 - light * 40.0) as u8)
        };
        let tri = vec![
            c + Vec2::new(a0.cos(), a0.sin()) * inner_r,
            c + Vec2::new(a0.cos(), a0.sin()) * glass_r,
            c + Vec2::new(a1.cos(), a1.sin()) * glass_r,
            c + Vec2::new(a1.cos(), a1.sin()) * inner_r,
        ];
        painter.add(egui::Shape::convex_polygon(
            tri,
            facet_col,
            Stroke::new(sc.px(0.5), Color32::from_rgba_unmultiplied(24, 12, 4, 70)),
        ));
    }

    painter.circle_filled(c, glass_r * 0.56, mid_col);
    painter.circle_filled(c, glass_r * 0.34, core_col);
    painter.circle_filled(
        c - Vec2::new(sc.px(4.0), sc.px(4.2)),
        sc.px(if power_on { 2.5 } else { 1.8 }),
        Color32::from_rgba_unmultiplied(
            255,
            250,
            232,
            if power_on { (140.0 + glow * 105.0) as u8 } else { 42 },
        ),
    );
}

/// Bottom dark charcoal utility strip (`y = 344..390`): OS buttons (left), `1A | VT-5` pill,
/// stacked branding (center), OUTPUT label + small knurled silver-metal output trim knob (right).
fn draw_charcoal_utility_strip(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    state: &EditorState,
    sc: &Scaled,
    full_rect: Rect,
    active_model: EqModel,
) {
    let top_y = sc.pt(0.0, STRIP_Y).y;
    let strip_rect = Rect::from_min_max(Pos2::new(full_rect.left(), top_y), full_rect.max);

    // Matte dark charcoal strip (#1B1E23) with subtle bottom darkening.
    painter.rect_filled(strip_rect, CornerRadius::ZERO, STRIP_BG);
    let lower_half = Rect::from_min_max(
        Pos2::new(full_rect.left(), sc.pt(0.0, STRIP_Y + STRIP_H * 0.52).y),
        full_rect.max,
    );
    painter.rect_filled(
        lower_half,
        CornerRadius::ZERO,
        Color32::from_rgba_unmultiplied(0, 0, 0, 26),
    );

    // Sharp dark/light bevel seam separating faceplate and charcoal utility strip.
    painter.line_segment(
        [Pos2::new(full_rect.left(), top_y), Pos2::new(full_rect.right(), top_y)],
        Stroke::new(sc.px(1.6), Color32::from_rgb(0x09, 0x0B, 0x0E)),
    );
    painter.line_segment(
        [
            Pos2::new(full_rect.left(), top_y + sc.px(1.5)),
            Pos2::new(full_rect.right(), top_y + sc.px(1.5)),
        ],
        Stroke::new(sc.px(1.0), STRIP_TOP_EDGE),
    );

    let cy = STRIP_Y + STRIP_H * 0.5;

    // LEFT: OS label + compact 1X / 2X / 4X hardware buttons.
    draw_centered_label(painter, sc.pt(32.0, cy), "OS", sc.font_px(11.0), STRIP_MUTED);

    let current_os = state.params.oversampling.value();
    for (val, label, cx) in [
        (Oversampling::X1, "1X", 74.0_f32),
        (Oversampling::X2, "2X", 112.0_f32),
        (Oversampling::X4, "4X", 150.0_f32),
    ] {
        let r = sc.rect_center_size(cx, cy, 33.0, 22.0);
        let resp = ui.interact(r, ui.id().with(("strip_os", label)), Sense::click());
        if resp.clicked() {
            set_param_value(setter, &state.params.oversampling, val);
        }
        let active = current_os == val;
        let rounding = sc.cr(3.0);
        let bg = if active {
            Color32::from_rgb(0x36, 0x5B, 0x73)
        } else if resp.hovered() {
            Color32::from_rgb(0x25, 0x2A, 0x32)
        } else {
            Color32::from_rgb(0x13, 0x16, 0x1A)
        };
        let border = if active {
            Color32::from_rgb(0x7B, 0xA4, 0xBF)
        } else if resp.hovered() {
            Color32::from_rgb(0x47, 0x50, 0x5D)
        } else {
            Color32::from_rgb(0x2D, 0x33, 0x3C)
        };
        painter.rect_filled(r, rounding, bg);
        painter.rect_stroke(r, rounding, Stroke::new(sc.px(1.0), border), StrokeKind::Inside);
        draw_centered_label(
            painter,
            r.center(),
            label,
            sc.font_px(10.0),
            if active || resp.hovered() { STRIP_TEXT } else { STRIP_MUTED },
        );
    }

    // Dual-mode 1A | VT-5 selector pill beside OS buttons.
    painter.line_segment(
        [sc.pt(178.0, STRIP_Y + 11.0), sc.pt(178.0, STRIP_Y + STRIP_H - 11.0)],
        Stroke::new(sc.px(1.0), Color32::from_rgb(0x2D, 0x33, 0x3C)),
    );
    for (val, label, cx) in [
        (EqModel::Eqp1a, "1A", 206.0_f32),
        (EqModel::Vt5, "VT-5", 246.0_f32),
    ] {
        let r = sc.rect_center_size(cx, cy, 38.0, 22.0);
        let resp = ui.interact(r, ui.id().with(("strip_model", label)), Sense::click());
        if resp.clicked() {
            set_param_value(setter, &state.params.model, val);
            ui.ctx().request_repaint();
        }
        let active = active_model == val;
        let rounding = sc.cr(3.0);
        let bg = if active {
            if val == EqModel::Vt5 {
                Color32::from_rgb(0x8C, 0x1E, 0x2A)
            } else {
                Color32::from_rgb(0x36, 0x5B, 0x73)
            }
        } else if resp.hovered() {
            Color32::from_rgb(0x25, 0x2A, 0x32)
        } else {
            Color32::from_rgb(0x13, 0x16, 0x1A)
        };
        let border = if active {
            if val == EqModel::Vt5 {
                Color32::from_rgb(0xE0, 0x63, 0x70)
            } else {
                Color32::from_rgb(0x7B, 0xA4, 0xBF)
            }
        } else if resp.hovered() {
            Color32::from_rgb(0x47, 0x50, 0x5D)
        } else {
            Color32::from_rgb(0x2D, 0x33, 0x3C)
        };
        painter.rect_filled(r, rounding, bg);
        painter.rect_stroke(r, rounding, Stroke::new(sc.px(1.0), border), StrokeKind::Inside);
        draw_centered_label(
            painter,
            r.center(),
            label,
            sc.font_px(10.0),
            if active || resp.hovered() { STRIP_TEXT } else { STRIP_MUTED },
        );
    }

    // CENTER: Stacked silkscreen "QIVI FreeTec" above model-specific subtitle.
    let subtitle = match active_model {
        EqModel::Eqp1a => "P R O G R A M   E Q U A L I Z E R",
        EqModel::Vt5 => "V T - 5   V A C U U M   T U B E   E Q",
    };
    draw_centered_label(painter, sc.pt(450.0, STRIP_Y + 15.5), "QIVI FreeTec", sc.font_px(15.0), STRIP_TEXT);
    draw_centered_label(
        painter,
        sc.pt(450.0, STRIP_Y + 32.5),
        subtitle,
        sc.font_px(8.5),
        STRIP_MUTED,
    );

    // RIGHT: OUTPUT label + small knurled silver-metal knob (-12..+12 dB) with -12 / 0 / 12 / dB markings.
    draw_centered_label(painter, sc.pt(746.0, cy + 1.0), "OUTPUT", sc.font_px(10.5), STRIP_MUTED);
    draw_silver_output_knob(ui, painter, setter, &state.params.output_trim, sc, 814.0, cy + 2.0, 13.0);
}

/// Small knurled silver-metal Output Trim knob (`-12` to `+12 dB`) with white pointer line and `-12`, `0`, `12`, `dB`.
#[allow(clippy::too_many_arguments)]
fn draw_silver_output_knob(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    setter: &ParamSetter,
    param: &FloatParam,
    sc: &Scaled,
    vx: f32,
    vy: f32,
    vr: f32,
) {
    let center = sc.pt(vx, vy);
    let radius = sc.px(vr);
    let hit_rect = Rect::from_center_size(center, Vec2::splat(sc.px(vr * 2.7)));
    let resp = ui.interact(hit_rect, ui.id().with("output_trim_silver"), Sense::click_and_drag());

    handle_continuous_knob_input(ui, &resp, setter, param, sc);

    let norm = param.modulated_normalized_value().clamp(0.0, 1.0);
    let start_angle = -PI * 0.5 - 2.356_194_5;
    let end_angle = -PI * 0.5 + 2.356_194_5;
    let val_angle = start_angle + norm * (end_angle - start_angle);

    // Markings: 0 (top), -12 (bottom-left), 12 (bottom-right), dB (right).
    draw_centered_label(painter, sc.pt(vx, vy - 18.0), "0", sc.font_px(8.0), STRIP_MUTED);
    draw_centered_label(painter, sc.pt(vx - 21.5, vy + 12.0), "-12", sc.font_px(8.0), STRIP_MUTED);
    draw_centered_label(painter, sc.pt(vx + 20.5, vy + 12.0), "12", sc.font_px(8.0), STRIP_MUTED);
    draw_centered_label(painter, sc.pt(vx + 40.0, vy - 1.0), "dB", sc.font_px(9.5), STRIP_MUTED);

    // Drop shadow.
    painter.circle_filled(
        center + Vec2::new(sc.px(1.2), sc.px(2.0)),
        radius + sc.px(1.0),
        Color32::from_rgba_unmultiplied(0, 0, 0, 130),
    );

    // Knurled silver rim (18 radial notches around the machined perimeter).
    painter.circle_filled(center, radius, CHROME_LO);
    for k in 0..18 {
        let a = val_angle + (k as f32) * (2.0 * PI / 18.0);
        let dir = Vec2::new(a.cos(), a.sin());
        let p0 = center + dir * (radius * 0.78);
        let p1 = center + dir * (radius * 1.02);
        let light = ((-dir.x * 0.707 - dir.y * 0.707) * 0.5 + 0.5).clamp(0.0, 1.0);
        let tooth_col = lerp_color(
            Color32::from_rgb(0x4A, 0x52, 0x5B),
            Color32::from_rgb(0xE2, 0xE8, 0xEE),
            light,
        );
        painter.line_segment([p0, p1], Stroke::new(sc.px(1.5), tooth_col));
    }

    // Brushed metallic aluminum top cap.
    let cap_r = radius * 0.80;
    painter.circle_filled(center, cap_r, CHROME_MID);
    painter.circle_filled(
        center - Vec2::new(sc.px(1.8), sc.px(1.8)),
        cap_r * 0.72,
        CHROME_HI,
    );
    painter.circle_stroke(
        center,
        cap_r,
        Stroke::new(
            sc.px(0.9),
            if resp.hovered() || resp.dragged() {
                POINTER_WHITE
            } else {
                CHROME_LO
            },
        ),
    );

    // Crisp white pointer line (subtle dark under-stroke for high contrast against brushed silver).
    let dir = Vec2::new(val_angle.cos(), val_angle.sin());
    let p0 = center + dir * (cap_r * 0.18);
    let p1 = center + dir * (radius * 0.94);
    painter.line_segment([p0, p1], Stroke::new(sc.px(3.2), Color32::from_rgba_unmultiplied(15, 18, 22, 185)));
    painter.line_segment([p0, p1], Stroke::new(sc.px(1.9), POINTER_WHITE));

    // Compact numeric readout shown ONLY while hovering or dragging.
    if resp.hovered() || resp.dragged() {
        let readout = format!("{:+.1} dB", param.value());
        draw_hover_value_badge(
            painter,
            sc,
            Pos2::new(center.x, center.y - radius - sc.px(20.0)),
            &readout,
        );
    }
}

fn draw_resize_grip(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    painter: &egui::Painter,
    state: &mut EditorState,
    sc: &Scaled,
    full_rect: Rect,
) {
    let grip_rect = sc.rect(884.0, 374.0, 898.0, 388.0);
    let resp = ui.interact(
        grip_rect,
        ui.id().with("aspect_resize_grip"),
        Sense::click_and_drag(),
    );

    if resp.hovered() || resp.dragged() {
        ctx.set_cursor_icon(CursorIcon::ResizeNwSe);
    }

    if resp.double_clicked() {
        apply_resize(
            &state.editor_state,
            &state.gui_context,
            &mut state.last_resize,
            EDITOR_WIDTH,
            EDITOR_HEIGHT,
            true,
        );
    } else if resp.dragged() {
        if let Some(pointer_pos) = resp.interact_pointer_pos() {
            // Project pointer offset onto the 900:390 diagonal aspect vector.
            let desired = (pointer_pos - full_rect.min) + Vec2::splat(sc.px(6.0));
            let dot = desired.x * VIRTUAL_W + desired.y * VIRTUAL_H;
            let norm_sq = VIRTUAL_W * VIRTUAL_W + VIRTUAL_H * VIRTUAL_H;
            let scale = (dot / norm_sq).clamp(MIN_SCALE, MAX_SCALE);
            let new_w = (scale * VIRTUAL_W).round().clamp(675.0, 1575.0) as u32;
            let new_h = ((new_w as f32) * (VIRTUAL_H / VIRTUAL_W))
                .floor()
                .clamp(292.0, 682.0) as u32;
            apply_resize(
                &state.editor_state,
                &state.gui_context,
                &mut state.last_resize,
                new_w,
                new_h,
                false,
            );
        }
    }

    let grip_col = if resp.hovered() || resp.dragged() {
        SILKSCREEN
    } else {
        Color32::from_rgb(0x46, 0x4E, 0x58)
    };
    let stroke = Stroke::new(sc.px(1.2), grip_col);
    for d in [4.0_f32, 8.0_f32, 12.0_f32] {
        painter.line_segment([sc.pt(898.0 - d, 388.0), sc.pt(898.0, 388.0 - d)], stroke);
    }
}

fn draw_centered_label(
    painter: &egui::Painter,
    center: Pos2,
    text: &str,
    size: f32,
    color: Color32,
) {
    let galley = painter.layout_no_wrap(
        text.to_string(),
        FontId::new(size, FontFamily::Proportional),
        color,
    );
    let pos = center - galley.size() * 0.5;
    painter.galley(pos, galley, color);
}

fn draw_hover_value_badge(painter: &egui::Painter, sc: &Scaled, center: Pos2, text: &str) {
    let galley = painter.layout_no_wrap(
        text.to_string(),
        FontId::new(sc.font_px(10.5), FontFamily::Monospace),
        POINTER_WHITE,
    );
    let pad = Vec2::new(sc.px(10.0), sc.px(4.5));
    let rect = Rect::from_center_size(center, galley.size() + pad);
    let rounding = sc.cr(3.0);
    painter.rect_filled(
        rect,
        rounding,
        Color32::from_rgba_unmultiplied(16, 20, 25, 232),
    );
    painter.rect_stroke(
        rect,
        rounding,
        Stroke::new(sc.px(1.0), Color32::from_rgb(0x6D, 0x89, 0x9C)),
        StrokeKind::Inside,
    );
    painter.galley(rect.center() - galley.size() * 0.5, galley, POINTER_WHITE);
}

#[inline]
fn lerp_color(a: Color32, b: Color32, t: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    Color32::from_rgb(
        (a.r() as f32 + t * (b.r() as f32 - a.r() as f32)).round() as u8,
        (a.g() as f32 + t * (b.g() as f32 - a.g() as f32)).round() as u8,
        (a.b() as f32 + t * (b.b() as f32 - a.b() as f32)).round() as u8,
    )
}

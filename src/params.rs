use nih_plug::prelude::*;
use nih_plug_egui::EguiState;
use std::sync::Arc;

/// Stepped low-frequency shelf corner frequencies on the EQP-1A.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum LowFreq {
    #[name = "20 Hz"]
    Hz20,
    #[name = "30 Hz"]
    Hz30,
    #[name = "60 Hz"]
    Hz60,
    #[name = "100 Hz"]
    Hz100,
}

impl LowFreq {
    /// Returns the nominal corner frequency in Hz.
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Hz20 => 20.0,
            Self::Hz30 => 30.0,
            Self::Hz60 => 60.0,
            Self::Hz100 => 100.0,
        }
    }
}

/// Stepped high-frequency bell peak frequencies on the EQP-1A.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum HighFreq {
    #[name = "3 kHz"]
    Khz3,
    #[name = "4 kHz"]
    Khz4,
    #[name = "5 kHz"]
    Khz5,
    #[name = "8 kHz"]
    Khz8,
    #[name = "10 kHz"]
    Khz10,
    #[name = "12 kHz"]
    Khz12,
    #[name = "16 kHz"]
    Khz16,
}

impl HighFreq {
    /// Returns the nominal peak frequency in Hz.
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Khz3 => 3_000.0,
            Self::Khz4 => 4_000.0,
            Self::Khz5 => 5_000.0,
            Self::Khz8 => 8_000.0,
            Self::Khz10 => 10_000.0,
            Self::Khz12 => 12_000.0,
            Self::Khz16 => 16_000.0,
        }
    }
}

/// Stepped high-frequency attenuation shelf frequencies on the EQP-1A.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum HighAttenFreq {
    #[name = "5 kHz"]
    Khz5,
    #[name = "10 kHz"]
    Khz10,
    #[name = "20 kHz"]
    Khz20,
}

impl HighAttenFreq {
    /// Returns the nominal attenuation shelf frequency in Hz.
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Khz5 => 5_000.0,
            Self::Khz10 => 10_000.0,
            Self::Khz20 => 20_000.0,
        }
    }
}

/// Nonlinear tube/transformer oversampling factor.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Oversampling {
    #[name = "1x"]
    X1,
    #[name = "2x"]
    X2,
    #[name = "4x"]
    X4,
}

impl Oversampling {
    /// Returns the integer oversampling multiplier.
    #[inline]
    pub fn factor(self) -> usize {
        match self {
            Self::X1 => 1,
            Self::X2 => 2,
            Self::X4 => 4,
        }
    }
}

/// Active hardware equalizer engine (`1A` Pultec EQP-1A or `VT-5` D.W. Fearn VT-5).
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum EqModel {
    #[name = "1A"]
    Eqp1a,
    #[name = "VT-5"]
    Vt5,
}

/// Stepped VT-5 Low Boost corner frequencies.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vt5LowBoostFreq {
    #[name = "20 Hz"]
    Hz20,
    #[name = "40 Hz"]
    Hz40,
    #[name = "60 Hz"]
    Hz60,
    #[name = "100 Hz"]
    Hz100,
    #[name = "140 Hz"]
    Hz140,
}

impl Vt5LowBoostFreq {
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Hz20 => 20.0,
            Self::Hz40 => 40.0,
            Self::Hz60 => 60.0,
            Self::Hz100 => 100.0,
            Self::Hz140 => 140.0,
        }
    }
}

/// Stepped VT-5 Low Cut corner frequencies.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vt5LowCutFreq {
    #[name = "30 Hz"]
    Hz30,
    #[name = "40 Hz"]
    Hz40,
    #[name = "100 Hz"]
    Hz100,
    #[name = "400 Hz"]
    Hz400,
}

impl Vt5LowCutFreq {
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Hz30 => 30.0,
            Self::Hz40 => 40.0,
            Self::Hz100 => 100.0,
            Self::Hz400 => 400.0,
        }
    }
}

/// Stepped VT-5 Mid Cut notch frequencies.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vt5MidCutFreq {
    #[name = "200 Hz"]
    Hz200,
    #[name = "300 Hz"]
    Hz300,
    #[name = "400 Hz"]
    Hz400,
    #[name = "500 Hz"]
    Hz500,
    #[name = "600 Hz"]
    Hz600,
    #[name = "700 Hz"]
    Hz700,
}

impl Vt5MidCutFreq {
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Hz200 => 200.0,
            Self::Hz300 => 300.0,
            Self::Hz400 => 400.0,
            Self::Hz500 => 500.0,
            Self::Hz600 => 600.0,
            Self::Hz700 => 700.0,
        }
    }
}

/// Stepped VT-5 High Boost resonant peak frequencies.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vt5HighBoostFreq {
    #[name = "1.5 kHz"]
    Khz1_5,
    #[name = "3 kHz"]
    Khz3,
    #[name = "4 kHz"]
    Khz4,
    #[name = "5 kHz"]
    Khz5,
    #[name = "8 kHz"]
    Khz8,
    #[name = "10 kHz"]
    Khz10,
    #[name = "12 kHz"]
    Khz12,
    #[name = "16 kHz"]
    Khz16,
}

impl Vt5HighBoostFreq {
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Khz1_5 => 1_500.0,
            Self::Khz3 => 3_000.0,
            Self::Khz4 => 4_000.0,
            Self::Khz5 => 5_000.0,
            Self::Khz8 => 8_000.0,
            Self::Khz10 => 10_000.0,
            Self::Khz12 => 12_000.0,
            Self::Khz16 => 16_000.0,
        }
    }
}

/// Stepped VT-5 High Cut shelf corner frequencies.
#[derive(Enum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vt5HighCutFreq {
    #[name = "1.7 kHz"]
    Khz1_7,
    #[name = "4 kHz"]
    Khz4,
    #[name = "10 kHz"]
    Khz10,
    #[name = "28 kHz"]
    Khz28,
}

impl Vt5HighCutFreq {
    #[inline]
    pub fn freq_hz(self) -> f64 {
        match self {
            Self::Khz1_7 => 1_700.0,
            Self::Khz4 => 4_000.0,
            Self::Khz10 => 10_000.0,
            Self::Khz28 => 28_000.0,
        }
    }
}

/// Maps a 0..=10 dial position to the calibrated `10kΩ` Allen-Bradley Audio/Logarithmic
/// pot taper (`JA-1031`, smooth strictly monotonic `0.0 -> 0.0`, `10.0 -> 1.0`) for low boost.
#[inline]
#[allow(clippy::approx_constant)]
pub fn allen_bradley_audio_taper(dial: f32) -> f64 {
    let t = (dial as f64 / 10.0).clamp(0.0, 1.0);
    if t <= 0.0 {
        return 0.0;
    }
    if t >= 1.0 {
        return 1.0;
    }
    let tp = t.powf(3.14);
    let oq = (1.0 - t).powf(1.53);
    tp / (tp + 2.02 * oq)
}

/// Maps a 0..=10 dial position to the calibrated `100kΩ` Allen-Bradley Audio/Logarithmic
/// pot taper (`JA-1041`, smooth strictly monotonic `0.0 -> 0.0`, `10.0 -> 1.0`) for low attenuation.
#[inline]
pub fn audio_taper_100k(dial: f32) -> f64 {
    let t = (dial as f64 / 10.0).clamp(0.0, 1.0);
    if t <= 0.0 {
        return 0.0;
    }
    if t >= 1.0 {
        return 1.0;
    }
    let tp = t.powf(2.50);
    let oq = (1.0 - t).powf(1.66);
    tp / (tp + 2.51 * oq)
}

/// Maps a 0..=10 dial position to the authentic `10kΩ` Linear `JU-1031` High Boost pot
/// with subtle `t.powf(0.97)` taper matching UADx `HB = 2/4/6/8/10` within `0.06 dB`.
#[inline]
pub fn high_boost_taper(dial: f32) -> f64 {
    let t = (dial as f64 / 10.0).clamp(0.0, 1.0);
    t.powf(0.97)
}

/// Maps a 0..=10 dial position to the calibrated Bandwidth damping pot (`t.powf(0.91)`),
/// matching UADx `BW = 0/3/7/10` at `8 kHz` within `0.05 dB`.
#[inline]
pub fn bandwidth_taper(dial: f32) -> f64 {
    let t = (dial as f64 / 10.0).clamp(0.0, 1.0);
    t.powf(0.91)
}

/// Maps a 0..=10 dial position to a Linear pot taper (`JU-1021`),
/// returning a normalized `0.0..=1.0` value.
#[inline]
pub fn linear_taper(dial: f32) -> f64 {
    (dial as f64 / 10.0).clamp(0.0, 1.0)
}

type StringToValueFn = Arc<dyn Fn(&str) -> Option<f32> + Send + Sync>;

/// Parses typed DAW automation/text entry cleanly by stripping optional `dB` suffix or `Q` prefix.
fn s2v_f32_strip_units() -> StringToValueFn {
    Arc::new(|raw| {
        let mut s = raw.trim();
        if s.len() >= 2 && s[s.len() - 2..].eq_ignore_ascii_case("db") {
            s = s[..s.len() - 2].trim_end();
        }
        if let Some(rest) = s.strip_prefix(['q', 'Q']) {
            s = rest.trim_start_matches([':', ' ']);
        }
        s.parse::<f32>().ok()
    })
}

/// Exact hardware parameter map for the Pultec EQP-1A.
#[derive(Params)]
pub struct PultecParams {
    #[persist = "editor-state"]
    pub editor_state: Arc<EguiState>,

    #[id = "low_freq"]
    pub low_freq: EnumParam<LowFreq>,

    #[id = "low_boost"]
    pub low_boost: FloatParam,

    #[id = "low_atten"]
    pub low_atten: FloatParam,

    #[id = "high_freq"]
    pub high_freq: EnumParam<HighFreq>,

    #[id = "high_boost"]
    pub high_boost: FloatParam,

    #[id = "bandwidth"]
    pub bandwidth: FloatParam,

    #[id = "high_atten"]
    pub high_atten: FloatParam,

    #[id = "high_atten_freq"]
    pub high_atten_freq: EnumParam<HighAttenFreq>,

    #[id = "eq_in"]
    pub eq_in: BoolParam,

    #[id = "power"]
    pub power: BoolParam,

    #[id = "oversampling"]
    pub oversampling: EnumParam<Oversampling>,

    #[id = "output_trim"]
    pub output_trim: FloatParam,

    // --- True Dual-Mode: D.W. Fearn VT-5 Parameters ---
    #[id = "model"]
    pub model: EnumParam<EqModel>,

    #[id = "vt5_in"]
    pub vt5_input_db: FloatParam,

    #[id = "vt5_lb"]
    pub vt5_low_boost: FloatParam,

    #[id = "vt5_lbf"]
    pub vt5_low_boost_freq: EnumParam<Vt5LowBoostFreq>,

    #[id = "vt5_lc"]
    pub vt5_low_cut: FloatParam,

    #[id = "vt5_lcf"]
    pub vt5_low_cut_freq: EnumParam<Vt5LowCutFreq>,

    #[id = "vt5_mc"]
    pub vt5_mid_cut: FloatParam,

    #[id = "vt5_mcf"]
    pub vt5_mid_cut_freq: EnumParam<Vt5MidCutFreq>,

    #[id = "vt5_hb"]
    pub vt5_high_boost: FloatParam,

    #[id = "vt5_hbf"]
    pub vt5_high_boost_freq: EnumParam<Vt5HighBoostFreq>,

    #[id = "vt5_q"]
    pub vt5_hf_q: FloatParam,

    #[id = "vt5_hc"]
    pub vt5_high_cut: FloatParam,

    #[id = "vt5_hcf"]
    pub vt5_high_cut_freq: EnumParam<Vt5HighCutFreq>,
}

impl Default for PultecParams {
    fn default() -> Self {
        Self {
            editor_state: EguiState::from_size(900, 390),
            low_freq: EnumParam::new("Low Freq", LowFreq::Hz60),
            low_boost: FloatParam::new(
                "Low Boost",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 10.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            low_atten: FloatParam::new(
                "Low Atten",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 10.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            high_freq: EnumParam::new("High Freq", HighFreq::Khz8),
            high_boost: FloatParam::new(
                "High Boost",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 10.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            bandwidth: FloatParam::new(
                "Bandwidth",
                5.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 10.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_value_to_string(Arc::new(|v| {
                if v <= 0.05 {
                    "Sharp".to_string()
                } else if v >= 9.95 {
                    "Broad".to_string()
                } else {
                    format!("{v:.1}")
                }
            }))
            .with_string_to_value(Arc::new(|s| {
                let trimmed = s.trim();
                if trimmed.eq_ignore_ascii_case("sharp") {
                    Some(0.0)
                } else if trimmed.eq_ignore_ascii_case("broad") {
                    Some(10.0)
                } else {
                    trimmed.parse::<f32>().ok()
                }
            })),
            high_atten: FloatParam::new(
                "High Atten",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 10.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            high_atten_freq: EnumParam::new("High Atten Freq", HighAttenFreq::Khz10),
            eq_in: BoolParam::new("EQ In", true),
            power: BoolParam::new("Power", true),
            oversampling: EnumParam::new("Oversampling", Oversampling::X2),
            output_trim: FloatParam::new(
                "Output Trim",
                0.0,
                FloatRange::Linear {
                    min: -12.0,
                    max: 12.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_unit(" dB")
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            model: EnumParam::new("Model", EqModel::Eqp1a),
            vt5_input_db: FloatParam::new(
                "VT-5 Input",
                0.0,
                FloatRange::Linear {
                    min: -9.0,
                    max: 9.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_unit(" dB")
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            vt5_low_boost: FloatParam::new(
                "VT-5 Low Boost",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 16.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_unit(" dB")
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            vt5_low_boost_freq: EnumParam::new("VT-5 Low Boost Freq", Vt5LowBoostFreq::Hz20),
            vt5_low_cut: FloatParam::new(
                "VT-5 Low Cut",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 18.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_unit(" dB")
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            vt5_low_cut_freq: EnumParam::new("VT-5 Low Cut Freq", Vt5LowCutFreq::Hz30),
            vt5_mid_cut: FloatParam::new(
                "VT-5 Mid Cut",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 16.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_unit(" dB")
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            vt5_mid_cut_freq: EnumParam::new("VT-5 Mid Cut Freq", Vt5MidCutFreq::Hz200),
            vt5_high_boost: FloatParam::new(
                "VT-5 High Boost",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 14.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_unit(" dB")
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            vt5_high_boost_freq: EnumParam::new("VT-5 High Boost Freq", Vt5HighBoostFreq::Khz1_5),
            vt5_hf_q: FloatParam::new(
                "VT-5 HF Q",
                0.6,
                FloatRange::Linear { min: 0.6, max: 1.7 },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_value_to_string(formatters::v2s_f32_rounded(2))
            .with_string_to_value(s2v_f32_strip_units()),
            vt5_high_cut: FloatParam::new(
                "VT-5 High Cut",
                0.0,
                FloatRange::Linear {
                    min: 0.0,
                    max: 14.0,
                },
            )
            .with_smoother(SmoothingStyle::Linear(5.0))
            .with_unit(" dB")
            .with_value_to_string(formatters::v2s_f32_rounded(1))
            .with_string_to_value(s2v_f32_strip_units()),
            vt5_high_cut_freq: EnumParam::new("VT-5 High Cut Freq", Vt5HighCutFreq::Khz1_7),
        }
    }
}

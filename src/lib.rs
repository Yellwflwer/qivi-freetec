use nih_plug::prelude::*;
use std::sync::atomic::Ordering;
use std::sync::Arc;

pub mod dsp;
pub mod editor;
pub mod params;

use dsp::oversampling::DelayLine;
use dsp::passive_eq::{PassiveEqChannel, PassiveEqSettings};
use dsp::vt5_eq::{Vt5EqSettings, Vt5PassiveEqChannel};
use dsp::{smooth_crossfade, FullChannelDsp, Vt5ChannelDsp};
use params::{
    EqModel, HighAttenFreq, HighFreq, LowFreq, Oversampling, PultecParams, Vt5HighBoostFreq,
    Vt5HighCutFreq, Vt5LowBoostFreq, Vt5LowCutFreq, Vt5MidCutFreq,
};

/// Raised-cosine crossfade duration in seconds for bypass / stepped frequency switches (10 ms).
const XFADE_SECONDS: f64 = 0.010;
/// Raised-cosine crossfade duration in seconds for oversampling mode changes (12 ms).
const OS_XFADE_SECONDS: f64 = 0.012;
/// Raised-cosine crossfade duration in seconds for live `1A <-> VT-5` model switching (6 ms).
const MODEL_XFADE_SECONDS: f64 = 0.006;
/// New FIR ring + 12-sample alignment warmup length in host samples while holding old OS at 100%.
const OS_WARMUP_SAMPLES: usize = 128;
/// Incoming model FIR alignment warmup length (`> 59`-sample latency) before 6 ms raised-cosine fade.
const MODEL_WARMUP_SAMPLES: usize = 64;
/// Digital silence threshold for auto-bypassing heavy oversampling math after 1.0 s.
const SILENCE_THRESH: f64 = 1e-12;

/// QIVI FreeTec Dual-Mode (`EQP-1A` | `VT-5`) Passive Program Equalizer plugin.
pub struct PultecEqp1a {
    params: Arc<PultecParams>,
    /// Post-amp stereo peak/RMS level for the GUI Jewel pilot lamp.
    pub jewel_level: Arc<AtomicF32>,

    sample_rate: f64,
    // --- EQP-1A Engine (100% preserved) ---
    channels: [FullChannelDsp; 2],
    /// Pre-allocated shadow DSP channels holding the previous OS FIR state during OS switches.
    os_xfade_ch: [FullChannelDsp; 2],
    /// Secondary passive EQ channels used only during 10 ms stepped-switch crossfades.
    xfade_eq: [PassiveEqChannel; 2],
    /// Secondary passive EQ channels for `os_xfade_ch` when a stepped switch overlaps an OS crossfade.
    os_xfade_eq: [PassiveEqChannel; 2],

    // --- D.W. Fearn VT-5 Engine ---
    vt5_channels: [Vt5ChannelDsp; 2],
    vt5_os_xfade_ch: [Vt5ChannelDsp; 2],
    vt5_xfade_eq: [Vt5PassiveEqChannel; 2],
    vt5_os_xfade_eq: [Vt5PassiveEqChannel; 2],

    // Shared oversampling & model crossfade state
    os_xfade_from: Oversampling,
    os_warmup_samples: usize,
    os_xfade: f64,
    os_xfade_step_inc: f64,
    pending_os: Option<Oversampling>,

    prev_model: EqModel,
    model_warmup_samples: usize,
    model_xfade: f64,
    model_xfade_step_inc: f64,
    pending_model: Option<EqModel>,

    /// Latency-matched dry delay lines for click-free, phase-aligned `power` bypass.
    dry_delay: [DelayLine<128>; 2],

    // 10 ms crossfade states (0.0 -> 1.0).
    power_xfade: f64,
    eq_in_xfade: f64,
    step_xfade: f64,
    vt5_step_xfade: f64,
    xfade_step_inc: f64,

    // Previous stepped switch states for click-free crossfade detection.
    prev_low_freq: LowFreq,
    prev_high_freq: HighFreq,
    prev_high_atten_freq: HighAttenFreq,
    prev_eq_settings: PassiveEqSettings,
    prev_os: Oversampling,

    prev_vt5_lb_freq: Vt5LowBoostFreq,
    prev_vt5_lc_freq: Vt5LowCutFreq,
    prev_vt5_mc_freq: Vt5MidCutFreq,
    prev_vt5_hb_freq: Vt5HighBoostFreq,
    prev_vt5_hc_freq: Vt5HighCutFreq,
    prev_vt5_settings: Vt5EqSettings,

    // Silence auto-bypass & bypass state reset tracking.
    silence_samples: usize,
    is_sleeping: bool,
    was_bypassed: bool,
    prev_out_peak: f64,
    jewel_env: f32,
    jewel_decay: f32,
    dither_state: u64,
}

impl Default for PultecEqp1a {
    fn default() -> Self {
        let default_rate = 48_000.0;
        let params = Arc::new(PultecParams::default());
        let prev_low_freq = params.low_freq.value();
        let prev_high_freq = params.high_freq.value();
        let prev_high_atten_freq = params.high_atten_freq.value();
        let prev_os = params.oversampling.value();
        let prev_model = params.model.value();
        let prev_vt5_lb_freq = params.vt5_low_boost_freq.value();
        let prev_vt5_lc_freq = params.vt5_low_cut_freq.value();
        let prev_vt5_mc_freq = params.vt5_mid_cut_freq.value();
        let prev_vt5_hb_freq = params.vt5_high_boost_freq.value();
        let prev_vt5_hc_freq = params.vt5_high_cut_freq.value();

        Self {
            params,
            jewel_level: Arc::new(AtomicF32::new(0.0)),
            sample_rate: default_rate,
            channels: [
                FullChannelDsp::new(default_rate),
                FullChannelDsp::new(default_rate),
            ],
            os_xfade_ch: [
                FullChannelDsp::new(default_rate),
                FullChannelDsp::new(default_rate),
            ],
            xfade_eq: [
                PassiveEqChannel::new(default_rate),
                PassiveEqChannel::new(default_rate),
            ],
            os_xfade_eq: [
                PassiveEqChannel::new(default_rate),
                PassiveEqChannel::new(default_rate),
            ],
            vt5_channels: [
                Vt5ChannelDsp::new(default_rate),
                Vt5ChannelDsp::new(default_rate),
            ],
            vt5_os_xfade_ch: [
                Vt5ChannelDsp::new(default_rate),
                Vt5ChannelDsp::new(default_rate),
            ],
            vt5_xfade_eq: [
                Vt5PassiveEqChannel::new(default_rate),
                Vt5PassiveEqChannel::new(default_rate),
            ],
            vt5_os_xfade_eq: [
                Vt5PassiveEqChannel::new(default_rate),
                Vt5PassiveEqChannel::new(default_rate),
            ],
            os_xfade_from: prev_os,
            os_warmup_samples: 0,
            os_xfade: 1.0,
            os_xfade_step_inc: 1.0 / (OS_XFADE_SECONDS * default_rate),
            pending_os: None,
            prev_model,
            model_warmup_samples: 0,
            model_xfade: 1.0,
            model_xfade_step_inc: 1.0 / (MODEL_XFADE_SECONDS * default_rate),
            pending_model: None,
            dry_delay: [DelayLine::new(), DelayLine::new()],
            power_xfade: 1.0,
            eq_in_xfade: 1.0,
            step_xfade: 1.0,
            vt5_step_xfade: 1.0,
            xfade_step_inc: 1.0 / (XFADE_SECONDS * default_rate),
            prev_low_freq,
            prev_high_freq,
            prev_high_atten_freq,
            prev_eq_settings: PassiveEqSettings::default(),
            prev_os,
            prev_vt5_lb_freq,
            prev_vt5_lc_freq,
            prev_vt5_mc_freq,
            prev_vt5_hb_freq,
            prev_vt5_hc_freq,
            prev_vt5_settings: Vt5EqSettings::default(),
            silence_samples: 0,
            is_sleeping: false,
            was_bypassed: false,
            prev_out_peak: 0.0,
            jewel_env: 0.0,
            jewel_decay: (-1.0_f32 / (0.080 * default_rate as f32)).exp(),
            dither_state: 0x9E37_79B9_7F4A_7C15_u64,
        }
    }
}

impl PultecEqp1a {
    #[inline]
    fn start_os_transition(&mut self, next_os: Oversampling) {
        self.os_xfade_ch = self.channels.clone();
        self.os_xfade_eq = self.xfade_eq.clone();
        self.vt5_os_xfade_ch = self.vt5_channels.clone();
        self.vt5_os_xfade_eq = self.vt5_xfade_eq.clone();
        self.os_xfade_from = self.prev_os;
        for ch in &mut self.channels {
            ch.reset_oversamplers();
        }
        for ch in &mut self.vt5_channels {
            ch.reset_oversamplers();
        }
        self.prev_os = next_os;
        self.os_warmup_samples = OS_WARMUP_SAMPLES;
        self.os_xfade = 0.0;
        self.pending_os = None;
    }

    #[inline]
    fn start_model_transition(&mut self, next_model: EqModel) {
        self.prev_model = next_model;
        match next_model {
            EqModel::Eqp1a => {
                for ch in &mut self.channels {
                    ch.reset();
                }
                for xeq in &mut self.xfade_eq {
                    xeq.reset();
                }
            }
            EqModel::Vt5 => {
                for ch in &mut self.vt5_channels {
                    ch.reset();
                }
                for xeq in &mut self.vt5_xfade_eq {
                    xeq.reset();
                }
            }
        }
        self.model_warmup_samples = MODEL_WARMUP_SAMPLES;
        self.model_xfade = 0.0;
        self.pending_model = None;
    }

    #[inline]
    fn reset_dsp_engines(&mut self) {
        for ch in &mut self.channels {
            ch.reset();
        }
        for ch in &mut self.os_xfade_ch {
            ch.reset();
        }
        for xeq in &mut self.xfade_eq {
            xeq.reset();
        }
        for xeq in &mut self.os_xfade_eq {
            xeq.reset();
        }
        for ch in &mut self.vt5_channels {
            ch.reset();
        }
        for ch in &mut self.vt5_os_xfade_ch {
            ch.reset();
        }
        for xeq in &mut self.vt5_xfade_eq {
            xeq.reset();
        }
        for xeq in &mut self.vt5_os_xfade_eq {
            xeq.reset();
        }
        self.os_warmup_samples = 0;
        self.os_xfade = 1.0;
        self.pending_os = None;
        self.model_warmup_samples = 0;
        self.model_xfade = 1.0;
        self.pending_model = None;
    }

    /// Evaluates one channel of the EQP-1A engine (including OS crossfade if active).
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn eval_eqp1a_channel(
        &mut self,
        ch: usize,
        x: f64,
        active_os: Oversampling,
        os_transition: bool,
        settings: &PassiveEqSettings,
        output_trim_db: f64,
    ) -> f64 {
        let xfade_opt = if self.step_xfade < 1.0 {
            Some(&mut self.xfade_eq[ch])
        } else {
            None
        };
        let new_wet = self.channels[ch].process_sample(
            x,
            active_os,
            self.eq_in_xfade,
            self.step_xfade,
            settings,
            &self.prev_eq_settings,
            xfade_opt,
            output_trim_db,
        );
        if os_transition {
            let os_xfade_opt = if self.step_xfade < 1.0 {
                Some(&mut self.os_xfade_eq[ch])
            } else {
                None
            };
            let old_wet = self.os_xfade_ch[ch].process_sample(
                x,
                self.os_xfade_from,
                self.eq_in_xfade,
                self.step_xfade,
                settings,
                &self.prev_eq_settings,
                os_xfade_opt,
                output_trim_db,
            );
            if self.os_warmup_samples > 0 {
                old_wet
            } else {
                smooth_crossfade(old_wet, new_wet, self.os_xfade)
            }
        } else {
            new_wet
        }
    }

    /// Evaluates one channel of the D.W. Fearn VT-5 engine (including OS crossfade if active).
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn eval_vt5_channel(
        &mut self,
        ch: usize,
        x: f64,
        active_os: Oversampling,
        os_transition: bool,
        vt5_settings: &Vt5EqSettings,
        vt5_input_db: f64,
        output_trim_db: f64,
    ) -> f64 {
        let xfade_opt = if self.vt5_step_xfade < 1.0 {
            Some(&mut self.vt5_xfade_eq[ch])
        } else {
            None
        };
        let new_wet = self.vt5_channels[ch].process_sample(
            x,
            active_os,
            self.eq_in_xfade,
            self.vt5_step_xfade,
            vt5_settings,
            &self.prev_vt5_settings,
            xfade_opt,
            vt5_input_db,
            output_trim_db,
        );
        if os_transition {
            let os_xfade_opt = if self.vt5_step_xfade < 1.0 {
                Some(&mut self.vt5_os_xfade_eq[ch])
            } else {
                None
            };
            let old_wet = self.vt5_os_xfade_ch[ch].process_sample(
                x,
                self.os_xfade_from,
                self.eq_in_xfade,
                self.vt5_step_xfade,
                vt5_settings,
                &self.prev_vt5_settings,
                os_xfade_opt,
                vt5_input_db,
                output_trim_db,
            );
            if self.os_warmup_samples > 0 {
                old_wet
            } else {
                smooth_crossfade(old_wet, new_wet, self.os_xfade)
            }
        } else {
            new_wet
        }
    }

    /// Legacy EQP-1A per-frame entry point preserved for existing unit & QA tests.
    #[cfg(test)]
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn process_frame(
        &mut self,
        dry_samples: [f64; 2],
        num_channels: usize,
        power_on: bool,
        eq_in: bool,
        os: Oversampling,
        settings: &PassiveEqSettings,
        output_trim_db: f64,
        silence_limit: usize,
        jewel_decay: f32,
        low_freq: LowFreq,
        high_freq: HighFreq,
        high_atten_freq: HighAttenFreq,
    ) -> [f32; 2] {
        let vt5_default = Vt5EqSettings::default();
        self.process_frame_dual(
            dry_samples,
            num_channels,
            EqModel::Eqp1a,
            power_on,
            eq_in,
            os,
            settings,
            &vt5_default,
            0.0,
            output_trim_db,
            silence_limit,
            jewel_decay,
            low_freq,
            high_freq,
            high_atten_freq,
            self.prev_vt5_lb_freq,
            self.prev_vt5_lc_freq,
            self.prev_vt5_mc_freq,
            self.prev_vt5_hb_freq,
            self.prev_vt5_hc_freq,
        )
    }

    /// Processes one sample frame across both `EQP-1A` and `VT-5` engines with click-free crossfades.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn process_frame_dual(
        &mut self,
        dry_samples: [f64; 2],
        num_channels: usize,
        model: EqModel,
        power_on: bool,
        eq_in: bool,
        os: Oversampling,
        settings: &PassiveEqSettings,
        vt5_settings: &Vt5EqSettings,
        vt5_input_db: f64,
        output_trim_db: f64,
        silence_limit: usize,
        jewel_decay: f32,
        low_freq: LowFreq,
        high_freq: HighFreq,
        high_atten_freq: HighAttenFreq,
        vt5_lb_freq: Vt5LowBoostFreq,
        vt5_lc_freq: Vt5LowCutFreq,
        vt5_mc_freq: Vt5MidCutFreq,
        vt5_hb_freq: Vt5HighBoostFreq,
        vt5_hc_freq: Vt5HighCutFreq,
    ) -> [f32; 2] {
        let mut out_pair = [0.0_f32; 2];
        let latency = FullChannelDsp::CONSTANT_LATENCY_SAMPLES as usize;

        // Detect EQP-1A stepped frequency switch changes -> 10 ms raised-cosine crossfade.
        if low_freq != self.prev_low_freq
            || high_freq != self.prev_high_freq
            || high_atten_freq != self.prev_high_atten_freq
        {
            self.xfade_eq[0] = self.channels[0].passive_eq.clone();
            self.xfade_eq[1] = self.channels[1].passive_eq.clone();
            self.os_xfade_eq[0] = self.os_xfade_ch[0].passive_eq.clone();
            self.os_xfade_eq[1] = self.os_xfade_ch[1].passive_eq.clone();
            self.prev_eq_settings = PassiveEqSettings {
                low_freq_hz: self.prev_low_freq.freq_hz(),
                high_freq_hz: self.prev_high_freq.freq_hz(),
                high_atten_freq_hz: self.prev_high_atten_freq.freq_hz(),
                ..*settings
            };
            self.prev_low_freq = low_freq;
            self.prev_high_freq = high_freq;
            self.prev_high_atten_freq = high_atten_freq;
            self.step_xfade = 0.0;
        }

        // Detect VT-5 stepped frequency switch changes -> 10 ms raised-cosine crossfade.
        if vt5_lb_freq != self.prev_vt5_lb_freq
            || vt5_lc_freq != self.prev_vt5_lc_freq
            || vt5_mc_freq != self.prev_vt5_mc_freq
            || vt5_hb_freq != self.prev_vt5_hb_freq
            || vt5_hc_freq != self.prev_vt5_hc_freq
        {
            self.vt5_xfade_eq[0] = self.vt5_channels[0].passive_eq.clone();
            self.vt5_xfade_eq[1] = self.vt5_channels[1].passive_eq.clone();
            self.vt5_os_xfade_eq[0] = self.vt5_os_xfade_ch[0].passive_eq.clone();
            self.vt5_os_xfade_eq[1] = self.vt5_os_xfade_ch[1].passive_eq.clone();
            self.prev_vt5_settings = Vt5EqSettings {
                low_boost_freq_hz: self.prev_vt5_lb_freq.freq_hz(),
                low_cut_freq_hz: self.prev_vt5_lc_freq.freq_hz(),
                mid_cut_freq_hz: self.prev_vt5_mc_freq.freq_hz(),
                high_boost_freq_hz: self.prev_vt5_hb_freq.freq_hz(),
                high_cut_freq_hz: self.prev_vt5_hc_freq.freq_hz(),
                ..*vt5_settings
            };
            self.prev_vt5_lb_freq = vt5_lb_freq;
            self.prev_vt5_lc_freq = vt5_lc_freq;
            self.prev_vt5_mc_freq = vt5_mc_freq;
            self.prev_vt5_hb_freq = vt5_hb_freq;
            self.prev_vt5_hc_freq = vt5_hc_freq;
            self.vt5_step_xfade = 0.0;
        }

        // Detect live 1A <-> VT-5 model switches -> 64-sample FIR warmup + 6 ms raised-cosine crossfade.
        if model != self.prev_model {
            if self.model_warmup_samples > 0 || self.model_xfade < 1.0 {
                self.pending_model = Some(model);
            } else {
                self.start_model_transition(model);
            }
        } else if self.model_warmup_samples > 0 || self.model_xfade < 1.0 {
            self.pending_model = Some(model);
        }

        // Detect OS mode switches -> warmup 128 samples + 12 ms raised-cosine crossfade.
        if os != self.prev_os {
            if self.os_warmup_samples > 0 || self.os_xfade < 1.0 {
                self.pending_os = Some(os);
            } else {
                self.start_os_transition(os);
            }
        } else if self.os_warmup_samples > 0 || self.os_xfade < 1.0 {
            self.pending_os = Some(os);
        }

        // Advance 10 ms bypass/step crossfades.
        let target_power = if power_on { 1.0 } else { 0.0 };
        self.power_xfade = advance_ramp(self.power_xfade, target_power, self.xfade_step_inc);

        let target_eq_in = if eq_in { 1.0 } else { 0.0 };
        self.eq_in_xfade = advance_ramp(self.eq_in_xfade, target_eq_in, self.xfade_step_inc);

        if self.step_xfade < 1.0 {
            self.step_xfade = (self.step_xfade + self.xfade_step_inc).min(1.0);
        }
        if self.vt5_step_xfade < 1.0 {
            self.vt5_step_xfade = (self.vt5_step_xfade + self.xfade_step_inc).min(1.0);
        }

        // Check for digital silence across active inputs AND previous output tail.
        let mut max_in = 0.0_f64;
        for &v in dry_samples.iter().take(num_channels) {
            max_in = max_in.max(v.abs());
        }

        if max_in > SILENCE_THRESH || self.prev_out_peak > SILENCE_THRESH {
            self.silence_samples = 0;
            self.is_sleeping = false;
        } else {
            self.silence_samples = self.silence_samples.saturating_add(1);
            if self.silence_samples >= silence_limit && !self.is_sleeping {
                self.is_sleeping = true;
                self.reset_dsp_engines();
                for dl in &mut self.dry_delay {
                    dl.reset();
                }
                self.prev_out_peak = 0.0;
            }
        }

        // Sleeping on digital silence -> explicitly output zero and skip DSP.
        if self.is_sleeping {
            self.jewel_env *= jewel_decay;
            if !self.jewel_env.is_finite() || self.jewel_env.abs() < 1e-25 {
                self.jewel_env = 0.0;
            }
            return out_pair;
        }

        // Hard-bypassed -> keep dry latency-aligned and reset DSP states once on bypass entry.
        if self.power_xfade <= 0.0 {
            if !self.was_bypassed {
                self.was_bypassed = true;
                self.reset_dsp_engines();
            }
            let mut bypass_peak = 0.0_f64;
            for ch in 0..num_channels {
                let y = self.dry_delay[ch].process(dry_samples[ch], latency);
                let safe_y = if y.is_finite() { y } else { 0.0 };
                bypass_peak = bypass_peak.max(safe_y.abs());
                out_pair[ch] = safe_y as f32;
            }
            self.prev_out_peak = bypass_peak;
            self.jewel_env *= jewel_decay;
            if !self.jewel_env.is_finite() || self.jewel_env.abs() < 1e-25 {
                self.jewel_env = 0.0;
            }
            return out_pair;
        }

        self.was_bypassed = false;
        let active_os = self.prev_os;
        let os_transition = self.os_warmup_samples > 0 || self.os_xfade < 1.0;
        let model_transition = self.model_warmup_samples > 0 || self.model_xfade < 1.0;
        let active_model = self.prev_model;
        let mut max_out_f64 = 0.0_f64;
        let mut max_out = 0.0_f32;

        for ch in 0..num_channels {
            let dry_aligned = self.dry_delay[ch].process(dry_samples[ch], latency);

            let wet = if model_transition {
                let eq1a_y = self.eval_eqp1a_channel(
                    ch,
                    dry_samples[ch],
                    active_os,
                    os_transition,
                    settings,
                    output_trim_db,
                );
                let vt5_y = self.eval_vt5_channel(
                    ch,
                    dry_samples[ch],
                    active_os,
                    os_transition,
                    vt5_settings,
                    vt5_input_db,
                    output_trim_db,
                );
                let (old_y, new_y) = match active_model {
                    EqModel::Eqp1a => (vt5_y, eq1a_y),
                    EqModel::Vt5 => (eq1a_y, vt5_y),
                };
                if self.model_warmup_samples > 0 {
                    old_y
                } else {
                    smooth_crossfade(old_y, new_y, self.model_xfade)
                }
            } else {
                match active_model {
                    EqModel::Eqp1a => self.eval_eqp1a_channel(
                        ch,
                        dry_samples[ch],
                        active_os,
                        os_transition,
                        settings,
                        output_trim_db,
                    ),
                    EqModel::Vt5 => self.eval_vt5_channel(
                        ch,
                        dry_samples[ch],
                        active_os,
                        os_transition,
                        vt5_settings,
                        vt5_input_db,
                        output_trim_db,
                    ),
                }
            };

            let out = if self.power_xfade >= 1.0 {
                wet
            } else {
                smooth_crossfade(dry_aligned, wet, self.power_xfade)
            };

            let safe_out = if out.is_finite() && out.abs() >= 1e-25 {
                out
            } else {
                0.0
            };
            max_out_f64 = max_out_f64.max(safe_out.abs());
            let out_f32 = (safe_out + next_tpdf_dither(&mut self.dither_state)) as f32;
            out_pair[ch] = out_f32;
            max_out = max_out.max(out_f32.abs());
        }

        if os_transition {
            if self.os_warmup_samples > 0 {
                self.os_warmup_samples -= 1;
            } else if self.os_xfade < 1.0 {
                self.os_xfade = (self.os_xfade + self.os_xfade_step_inc).min(1.0);
                if self.os_xfade >= 1.0 {
                    if let Some(next_os) = self.pending_os.take() {
                        if next_os != self.prev_os {
                            self.start_os_transition(next_os);
                        }
                    }
                }
            }
        }

        if model_transition {
            if self.model_warmup_samples > 0 {
                self.model_warmup_samples -= 1;
            } else if self.model_xfade < 1.0 {
                self.model_xfade = (self.model_xfade + self.model_xfade_step_inc).min(1.0);
                if self.model_xfade >= 1.0 {
                    if let Some(next_model) = self.pending_model.take() {
                        if next_model != self.prev_model {
                            self.start_model_transition(next_model);
                        }
                    }
                }
            }
        }

        self.prev_out_peak = max_out_f64;
        if max_out > self.jewel_env {
            self.jewel_env = max_out;
        } else {
            self.jewel_env = jewel_decay * self.jewel_env + (1.0 - jewel_decay) * max_out;
        }
        if !self.jewel_env.is_finite() || self.jewel_env.abs() < 1e-25 {
            self.jewel_env = 0.0;
        }

        out_pair
    }
}

impl Plugin for PultecEqp1a {
    const NAME: &'static str = "QIVI FreeTec";
    const VENDOR: &'static str = "QIVI FreeTec";
    const URL: &'static str = "";
    const EMAIL: &'static str = "";
    const VERSION: &'static str = env!("CARGO_PKG_VERSION");

    const AUDIO_IO_LAYOUTS: &'static [AudioIOLayout] = &[
        AudioIOLayout {
            main_input_channels: NonZeroU32::new(2),
            main_output_channels: NonZeroU32::new(2),
            ..AudioIOLayout::const_default()
        },
        AudioIOLayout {
            main_input_channels: NonZeroU32::new(1),
            main_output_channels: NonZeroU32::new(1),
            ..AudioIOLayout::const_default()
        },
    ];

    const MIDI_INPUT: MidiConfig = MidiConfig::None;
    const SAMPLE_ACCURATE_AUTOMATION: bool = true;

    type SysExMessage = ();
    type BackgroundTask = ();

    fn params(&self) -> Arc<dyn Params> {
        self.params.clone()
    }

    fn editor(&mut self, _async_executor: AsyncExecutor<Self>) -> Option<Box<dyn Editor>> {
        editor::create(
            self.params.clone(),
            self.jewel_level.clone(),
            self.params.editor_state.clone(),
        )
    }

    fn initialize(
        &mut self,
        _audio_io_layout: &AudioIOLayout,
        buffer_config: &BufferConfig,
        context: &mut impl InitContext<Self>,
    ) -> bool {
        let sr = (buffer_config.sample_rate as f64).max(8_000.0);
        self.sample_rate = sr;
        for ch in &mut self.channels {
            ch.set_sample_rate(sr);
        }
        for ch in &mut self.os_xfade_ch {
            ch.set_sample_rate(sr);
        }
        for xeq in &mut self.xfade_eq {
            xeq.set_sample_rate(sr);
        }
        for xeq in &mut self.os_xfade_eq {
            xeq.set_sample_rate(sr);
        }
        for ch in &mut self.vt5_channels {
            ch.set_sample_rate(sr);
        }
        for ch in &mut self.vt5_os_xfade_ch {
            ch.set_sample_rate(sr);
        }
        for xeq in &mut self.vt5_xfade_eq {
            xeq.set_sample_rate(sr);
        }
        for xeq in &mut self.vt5_os_xfade_eq {
            xeq.set_sample_rate(sr);
        }
        self.xfade_step_inc = 1.0 / (XFADE_SECONDS * sr);
        self.os_xfade_step_inc = 1.0 / (OS_XFADE_SECONDS * sr);
        self.model_xfade_step_inc = 1.0 / (MODEL_XFADE_SECONDS * sr);
        self.jewel_decay = (-1.0_f32 / (0.080 * sr as f32)).exp();
        let os = self.params.oversampling.value();
        self.prev_os = os;
        self.prev_model = self.params.model.value();
        context.set_latency_samples(FullChannelDsp::latency_samples(os));
        self.reset();
        true
    }

    fn reset(&mut self) {
        self.reset_dsp_engines();
        for dl in &mut self.dry_delay {
            dl.reset();
        }
        let power_on = self.params.power.value();
        self.power_xfade = if power_on { 1.0 } else { 0.0 };
        self.eq_in_xfade = if self.params.eq_in.value() { 1.0 } else { 0.0 };
        self.step_xfade = 1.0;
        self.vt5_step_xfade = 1.0;
        self.prev_low_freq = self.params.low_freq.value();
        self.prev_high_freq = self.params.high_freq.value();
        self.prev_high_atten_freq = self.params.high_atten_freq.value();
        self.prev_os = self.params.oversampling.value();
        self.os_xfade_from = self.prev_os;
        self.prev_model = self.params.model.value();
        self.prev_vt5_lb_freq = self.params.vt5_low_boost_freq.value();
        self.prev_vt5_lc_freq = self.params.vt5_low_cut_freq.value();
        self.prev_vt5_mc_freq = self.params.vt5_mid_cut_freq.value();
        self.prev_vt5_hb_freq = self.params.vt5_high_boost_freq.value();
        self.prev_vt5_hc_freq = self.params.vt5_high_cut_freq.value();
        self.prev_eq_settings = PassiveEqSettings {
            low_freq_hz: self.prev_low_freq.freq_hz(),
            low_boost: self.params.low_boost.value(),
            low_atten: self.params.low_atten.value(),
            high_freq_hz: self.prev_high_freq.freq_hz(),
            high_boost: self.params.high_boost.value(),
            bandwidth: self.params.bandwidth.value(),
            high_atten: self.params.high_atten.value(),
            high_atten_freq_hz: self.prev_high_atten_freq.freq_hz(),
        };
        self.prev_vt5_settings = Vt5EqSettings {
            low_boost_freq_hz: self.prev_vt5_lb_freq.freq_hz(),
            low_boost_db: self.params.vt5_low_boost.value(),
            low_cut_freq_hz: self.prev_vt5_lc_freq.freq_hz(),
            low_cut_db: self.params.vt5_low_cut.value(),
            mid_cut_freq_hz: self.prev_vt5_mc_freq.freq_hz(),
            mid_cut_db: self.params.vt5_mid_cut.value(),
            high_boost_freq_hz: self.prev_vt5_hb_freq.freq_hz(),
            high_boost_db: self.params.vt5_high_boost.value(),
            hf_q: self.params.vt5_hf_q.value(),
            high_cut_freq_hz: self.prev_vt5_hc_freq.freq_hz(),
            high_cut_db: self.params.vt5_high_cut.value(),
        };
        self.silence_samples = 0;
        self.is_sleeping = false;
        self.was_bypassed = !power_on;
        self.prev_out_peak = 0.0;
        self.jewel_env = 0.0;
        self.dither_state = 0x9E37_79B9_7F4A_7C15_u64;
        self.jewel_level.store(0.0, Ordering::Relaxed);
    }

    fn process(
        &mut self,
        buffer: &mut Buffer,
        _aux: &mut AuxiliaryBuffers,
        _context: &mut impl ProcessContext<Self>,
    ) -> ProcessStatus {
        let num_channels = buffer.channels().min(2);
        let num_samples = buffer.samples();
        if num_channels == 0 || num_samples == 0 {
            return ProcessStatus::Normal;
        }

        let silence_limit = self.sample_rate as usize;
        let jewel_decay = self.jewel_decay;

        let model = self.params.model.value();
        let power_on = self.params.power.value();
        let eq_in = self.params.eq_in.value();
        let os = self.params.oversampling.value();
        let low_freq = self.params.low_freq.value();
        let high_freq = self.params.high_freq.value();
        let high_atten_freq = self.params.high_atten_freq.value();
        let vt5_lb_freq = self.params.vt5_low_boost_freq.value();
        let vt5_lc_freq = self.params.vt5_low_cut_freq.value();
        let vt5_mc_freq = self.params.vt5_mid_cut_freq.value();
        let vt5_hb_freq = self.params.vt5_high_boost_freq.value();
        let vt5_hc_freq = self.params.vt5_high_cut_freq.value();

        let shared_steady = power_on
            && eq_in
            && !self.is_sleeping
            && model == self.prev_model
            && os == self.prev_os
            && self.power_xfade >= 1.0
            && self.eq_in_xfade >= 1.0
            && self.os_warmup_samples == 0
            && self.os_xfade >= 1.0
            && self.pending_os.is_none()
            && self.model_warmup_samples == 0
            && self.model_xfade >= 1.0
            && self.pending_model.is_none()
            && !self.params.output_trim.smoothed.is_smoothing()
            && self.silence_samples.saturating_add(num_samples) < silence_limit;

        let is_steady_state = shared_steady
            && match model {
                EqModel::Eqp1a => {
                    low_freq == self.prev_low_freq
                        && high_freq == self.prev_high_freq
                        && high_atten_freq == self.prev_high_atten_freq
                        && self.step_xfade >= 1.0
                        && !self.params.low_boost.smoothed.is_smoothing()
                        && !self.params.low_atten.smoothed.is_smoothing()
                        && !self.params.high_boost.smoothed.is_smoothing()
                        && !self.params.bandwidth.smoothed.is_smoothing()
                        && !self.params.high_atten.smoothed.is_smoothing()
                }
                EqModel::Vt5 => {
                    vt5_lb_freq == self.prev_vt5_lb_freq
                        && vt5_lc_freq == self.prev_vt5_lc_freq
                        && vt5_mc_freq == self.prev_vt5_mc_freq
                        && vt5_hb_freq == self.prev_vt5_hb_freq
                        && vt5_hc_freq == self.prev_vt5_hc_freq
                        && self.vt5_step_xfade >= 1.0
                        && !self.params.vt5_input_db.smoothed.is_smoothing()
                        && !self.params.vt5_low_boost.smoothed.is_smoothing()
                        && !self.params.vt5_low_cut.smoothed.is_smoothing()
                        && !self.params.vt5_mid_cut.smoothed.is_smoothing()
                        && !self.params.vt5_high_boost.smoothed.is_smoothing()
                        && !self.params.vt5_hf_q.smoothed.is_smoothing()
                        && !self.params.vt5_high_cut.smoothed.is_smoothing()
                }
            };

        if is_steady_state {
            let output_trim_db = self.params.output_trim.value() as f64;
            let latency = FullChannelDsp::CONSTANT_LATENCY_SAMPLES as usize;

            let mut dither_state = self.dither_state;
            let mut block_max_in = 0.0_f64;
            let mut block_max_out_f64 = 0.0_f64;
            let mut block_max_out = 0.0_f32;

            match model {
                EqModel::Eqp1a => {
                    let settings = PassiveEqSettings {
                        low_freq_hz: low_freq.freq_hz(),
                        low_boost: self.params.low_boost.value(),
                        low_atten: self.params.low_atten.value(),
                        high_freq_hz: high_freq.freq_hz(),
                        high_boost: self.params.high_boost.value(),
                        bandwidth: self.params.bandwidth.value(),
                        high_atten: self.params.high_atten.value(),
                        high_atten_freq_hz: high_atten_freq.freq_hz(),
                    };

                    for (ch, channel_buf) in
                        buffer.as_slice().iter_mut().take(num_channels).enumerate()
                    {
                        let dsp = &mut self.channels[ch];
                        let dry_dl = &mut self.dry_delay[ch];
                        dsp.prepare_steady(os, &settings, output_trim_db);

                        macro_rules! run_eqp1a_steady {
                            ($step_fn:ident) => {
                                for sample in channel_buf.iter_mut().take(num_samples) {
                                    let raw = *sample;
                                    let a = raw.abs();
                                    let v = if (1e-25..f32::INFINITY).contains(&a) {
                                        raw as f64
                                    } else {
                                        0.0
                                    };
                                    block_max_in = block_max_in.max(v.abs());
                                    let _ = dry_dl.process(v, latency);
                                    let out = dsp.$step_fn(v);
                                    let oa = out.abs();
                                    let safe_out = if (1e-25..f64::INFINITY).contains(&oa) {
                                        out
                                    } else {
                                        0.0
                                    };
                                    block_max_out_f64 = block_max_out_f64.max(safe_out.abs());
                                    let out_f32 =
                                        (safe_out + next_tpdf_dither(&mut dither_state)) as f32;
                                    *sample = out_f32;
                                    block_max_out = block_max_out.max(out_f32.abs());
                                }
                            };
                        }

                        match os {
                            Oversampling::X1 => run_eqp1a_steady!(process_steady_x1),
                            Oversampling::X2 => run_eqp1a_steady!(process_steady_x2),
                            Oversampling::X4 => run_eqp1a_steady!(process_steady_x4),
                        }
                    }
                }
                EqModel::Vt5 => {
                    let vt5_settings = Vt5EqSettings {
                        low_boost_freq_hz: vt5_lb_freq.freq_hz(),
                        low_boost_db: self.params.vt5_low_boost.value(),
                        low_cut_freq_hz: vt5_lc_freq.freq_hz(),
                        low_cut_db: self.params.vt5_low_cut.value(),
                        mid_cut_freq_hz: vt5_mc_freq.freq_hz(),
                        mid_cut_db: self.params.vt5_mid_cut.value(),
                        high_boost_freq_hz: vt5_hb_freq.freq_hz(),
                        high_boost_db: self.params.vt5_high_boost.value(),
                        hf_q: self.params.vt5_hf_q.value(),
                        high_cut_freq_hz: vt5_hc_freq.freq_hz(),
                        high_cut_db: self.params.vt5_high_cut.value(),
                    };
                    let vt5_input_db = self.params.vt5_input_db.value() as f64;

                    for (ch, channel_buf) in
                        buffer.as_slice().iter_mut().take(num_channels).enumerate()
                    {
                        let dsp = &mut self.vt5_channels[ch];
                        let dry_dl = &mut self.dry_delay[ch];
                        dsp.prepare_steady(os, &vt5_settings, vt5_input_db, output_trim_db);

                        macro_rules! run_vt5_steady {
                            ($step_fn:ident) => {
                                for sample in channel_buf.iter_mut().take(num_samples) {
                                    let raw = *sample;
                                    let a = raw.abs();
                                    let v = if (1e-25..f32::INFINITY).contains(&a) {
                                        raw as f64
                                    } else {
                                        0.0
                                    };
                                    block_max_in = block_max_in.max(v.abs());
                                    let _ = dry_dl.process(v, latency);
                                    let out = dsp.$step_fn(v);
                                    let oa = out.abs();
                                    let safe_out = if (1e-25..f64::INFINITY).contains(&oa) {
                                        out
                                    } else {
                                        0.0
                                    };
                                    block_max_out_f64 = block_max_out_f64.max(safe_out.abs());
                                    let out_f32 =
                                        (safe_out + next_tpdf_dither(&mut dither_state)) as f32;
                                    *sample = out_f32;
                                    block_max_out = block_max_out.max(out_f32.abs());
                                }
                            };
                        }

                        match os {
                            Oversampling::X1 => run_vt5_steady!(process_steady_x1),
                            Oversampling::X2 => run_vt5_steady!(process_steady_x2),
                            Oversampling::X4 => run_vt5_steady!(process_steady_x4),
                        }
                    }
                }
            }

            self.dither_state = dither_state;
            self.was_bypassed = false;
            if block_max_in > SILENCE_THRESH || block_max_out_f64 > SILENCE_THRESH {
                self.silence_samples = 0;
            } else {
                self.silence_samples = self.silence_samples.saturating_add(num_samples);
            }
            self.prev_out_peak = block_max_out_f64;

            let block_decay = jewel_decay.powi(num_samples.min(i32::MAX as usize) as i32);
            if block_max_out > self.jewel_env {
                self.jewel_env = block_max_out;
            } else {
                self.jewel_env =
                    block_decay * self.jewel_env + (1.0 - block_decay) * block_max_out;
            }
            if !self.jewel_env.is_finite() || self.jewel_env.abs() < 1e-25 {
                self.jewel_env = 0.0;
            }
        } else {
            for mut channel_samples in buffer.iter_samples() {
                let model = self.params.model.value();
                let power_on = self.params.power.value();
                let eq_in = self.params.eq_in.value();
                let os = self.params.oversampling.value();

                let low_freq = self.params.low_freq.value();
                let high_freq = self.params.high_freq.value();
                let high_atten_freq = self.params.high_atten_freq.value();

                let vt5_lb_freq = self.params.vt5_low_boost_freq.value();
                let vt5_lc_freq = self.params.vt5_low_cut_freq.value();
                let vt5_mc_freq = self.params.vt5_mid_cut_freq.value();
                let vt5_hb_freq = self.params.vt5_high_boost_freq.value();
                let vt5_hc_freq = self.params.vt5_high_cut_freq.value();

                let settings = PassiveEqSettings {
                    low_freq_hz: low_freq.freq_hz(),
                    low_boost: self.params.low_boost.smoothed.next(),
                    low_atten: self.params.low_atten.smoothed.next(),
                    high_freq_hz: high_freq.freq_hz(),
                    high_boost: self.params.high_boost.smoothed.next(),
                    bandwidth: self.params.bandwidth.smoothed.next(),
                    high_atten: self.params.high_atten.smoothed.next(),
                    high_atten_freq_hz: high_atten_freq.freq_hz(),
                };
                let vt5_settings = Vt5EqSettings {
                    low_boost_freq_hz: vt5_lb_freq.freq_hz(),
                    low_boost_db: self.params.vt5_low_boost.smoothed.next(),
                    low_cut_freq_hz: vt5_lc_freq.freq_hz(),
                    low_cut_db: self.params.vt5_low_cut.smoothed.next(),
                    mid_cut_freq_hz: vt5_mc_freq.freq_hz(),
                    mid_cut_db: self.params.vt5_mid_cut.smoothed.next(),
                    high_boost_freq_hz: vt5_hb_freq.freq_hz(),
                    high_boost_db: self.params.vt5_high_boost.smoothed.next(),
                    hf_q: self.params.vt5_hf_q.smoothed.next(),
                    high_cut_freq_hz: vt5_hc_freq.freq_hz(),
                    high_cut_db: self.params.vt5_high_cut.smoothed.next(),
                };
                let vt5_input_db = self.params.vt5_input_db.smoothed.next() as f64;
                let output_trim_db = self.params.output_trim.smoothed.next() as f64;

                let mut dry_samples = [0.0_f64; 2];
                for (ch, s) in channel_samples.iter_mut().take(num_channels).enumerate() {
                    let raw = *s;
                    dry_samples[ch] = if raw.is_finite() && raw.abs() >= 1e-25 {
                        raw as f64
                    } else {
                        0.0
                    };
                }

                let out_pair = self.process_frame_dual(
                    dry_samples,
                    num_channels,
                    model,
                    power_on,
                    eq_in,
                    os,
                    &settings,
                    &vt5_settings,
                    vt5_input_db,
                    output_trim_db,
                    silence_limit,
                    jewel_decay,
                    low_freq,
                    high_freq,
                    high_atten_freq,
                    vt5_lb_freq,
                    vt5_lc_freq,
                    vt5_mc_freq,
                    vt5_hb_freq,
                    vt5_hc_freq,
                );

                for (ch, s) in channel_samples.iter_mut().take(num_channels).enumerate() {
                    *s = out_pair[ch];
                }
            }
        }

        self.jewel_level
            .store(self.jewel_env.clamp(0.0, 2.0), Ordering::Relaxed);
        ProcessStatus::Normal
    }
}

/// Generates one zero-mean triangular-PDF (TPDF) micro-dither sample (~2.0e-8 peak,
/// ~-154 dBFS) to decorrelate `f64 -> f32` truncation beat spurs while staying inaudible.
#[inline(always)]
fn next_tpdf_dither(state: &mut u64) -> f64 {
    let mut s = *state;
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    *state = s;
    let u1 = ((s & 0x00FF_FFFF) as f64) * (1.0 / 16_777_216.0);
    let u2 = (((s >> 24) & 0x00FF_FFFF) as f64) * (1.0 / 16_777_216.0);
    (u1 - u2) * 2.0e-8
}

#[inline]
fn advance_ramp(current: f64, target: f64, step: f64) -> f64 {
    if (target - current).abs() <= step {
        target
    } else if target > current {
        current + step
    } else {
        current - step
    }
}

impl ClapPlugin for PultecEqp1a {
    const CLAP_ID: &'static str = "com.qivifreetec.qivi-freetec";
    const CLAP_DESCRIPTION: Option<&'static str> =
        Some("QIVI FreeTec EQP-1A Passive Program Equalizer");
    const CLAP_MANUAL_URL: Option<&'static str> = None;
    const CLAP_SUPPORT_URL: Option<&'static str> = None;
    const CLAP_FEATURES: &'static [ClapFeature] = &[
        ClapFeature::AudioEffect,
        ClapFeature::Equalizer,
        ClapFeature::Stereo,
        ClapFeature::Mono,
    ];
}

impl Vst3Plugin for PultecEqp1a {
    const VST3_CLASS_ID: [u8; 16] = *b"QiviFreeTecEQP1A";
    const VST3_SUBCATEGORIES: &'static [Vst3SubCategory] =
        &[Vst3SubCategory::Fx, Vst3SubCategory::Eq];
}

nih_export_clap!(PultecEqp1a);
nih_export_vst3!(PultecEqp1a);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn os_switch_click_free_test() {
        let mut plugin = PultecEqp1a::default();
        let sr = 48_000.0;
        let silence_limit = sr as usize;
        let jewel_decay = (-1.0_f32 / (0.080 * sr as f32)).exp();
        let amp = 0.25_f64;
        let freq = 440.0_f64;
        let settings = PassiveEqSettings {
            low_freq_hz: 60.0,
            low_boost: 4.0,
            low_atten: 4.0,
            high_freq_hz: 8_000.0,
            high_boost: 5.0,
            bandwidth: 8.0,
            high_atten: 5.0,
            high_atten_freq_hz: 10_000.0,
        };

        let max_expected_step = 0.08_f32;
        let mut prev_l = 0.0_f32;
        let mut max_delta_after_settle = 0.0_f32;

        // Sliding 220-sample (~2 cycles of 440 Hz @ 48 kHz) peak envelope buffer for < 0.15 dB ripple check.
        const ENV_WIN: usize = 220;
        let mut env_ring = [0.0_f64; ENV_WIN];
        let mut baseline_peak = 0.0_f64;
        let mut max_ripple_db = 0.0_f64;

        // Stream 14,000 samples cycling 1x -> 2x -> 4x -> 1x PLUS rapid mid-fade switching (2x -> 4x at 9,000, then 4x -> 1x at 9,200).
        for n in 0..14_000usize {
            let os = if n < 2_500 {
                Oversampling::X1
            } else if n < 5_000 {
                Oversampling::X2
            } else if n < 7_500 {
                Oversampling::X4
            } else if n < 9_000 {
                Oversampling::X2
            } else if n < 9_200 {
                Oversampling::X4
            } else {
                Oversampling::X1
            };

            let x = amp * (2.0 * std::f64::consts::PI * freq * n as f64 / sr).sin();
            let out = plugin.process_frame(
                [x, x],
                2,
                true,
                true,
                os,
                &settings,
                0.0,
                silence_limit,
                jewel_decay,
                LowFreq::Hz60,
                HighFreq::Khz8,
                HighAttenFreq::Khz10,
            );
            assert!(out[0].is_finite() && out[1].is_finite());

            env_ring[n % ENV_WIN] = (out[0] as f64).abs();
            if n == 2_000 {
                baseline_peak = env_ring.iter().copied().fold(0.0_f64, f64::max);
            }

            if n > 256 {
                let d = (out[0] - prev_l).abs();
                max_delta_after_settle = max_delta_after_settle.max(d);
                assert!(
                    d < max_expected_step,
                    "Click detected at sample {n} (os={os:?}): delta={d:.5} ({prev_l:.5} -> {:.5})",
                    out[0]
                );
            }
            if n > 2_000 {
                let win_peak = env_ring.iter().copied().fold(0.0_f64, f64::max);
                let ripple_db = (20.0 * (win_peak / baseline_peak).log10()).abs();
                max_ripple_db = max_ripple_db.max(ripple_db);
                assert!(
                    ripple_db < 0.15,
                    "OS transition envelope ripple too large at sample {n} (os={os:?}): {ripple_db:.4} dB"
                );
            }
            prev_l = out[0];
        }

        assert!(
            max_delta_after_settle < max_expected_step && max_ripple_db < 0.15,
            "Transition failed: delta={max_delta_after_settle:.5}, ripple={max_ripple_db:.4} dB"
        );
    }

    #[test]
    fn dither_and_auto_sleep_zero_output_test() {
        let mut plugin = PultecEqp1a::default();
        let sr = 48_000.0;
        let silence_limit = sr as usize;
        let jewel_decay = plugin.jewel_decay;
        let settings = PassiveEqSettings::default();

        // 1. Feed an active tone briefly, then feed digital silence until auto-sleep triggers.
        for n in 0..2_048 {
            let x = 0.25 * (2.0 * std::f64::consts::PI * 1_000.0 * n as f64 / sr).sin();
            let _ = plugin.process_frame(
                [x, x],
                2,
                true,
                true,
                Oversampling::X2,
                &settings,
                0.0,
                silence_limit,
                jewel_decay,
                LowFreq::Hz60,
                HighFreq::Khz8,
                HighAttenFreq::Khz10,
            );
        }
        assert!(!plugin.is_sleeping);

        // Stream silence long enough for the 0.95 Hz DC blocker tail to settle below 1e-12 plus 1s silence_limit.
        for _ in 0..(silence_limit * 6) {
            let _ = plugin.process_frame(
                [0.0, 0.0],
                2,
                true,
                true,
                Oversampling::X2,
                &settings,
                0.0,
                silence_limit,
                jewel_decay,
                LowFreq::Hz60,
                HighFreq::Khz8,
                HighAttenFreq::Khz10,
            );
        }
        assert!(
            plugin.is_sleeping,
            "Auto-sleep must trigger on digital silence (dither must not prevent sleep)"
        );
        for _ in 0..16 {
            let out = plugin.process_frame(
                [0.0, 0.0],
                2,
                true,
                true,
                Oversampling::X2,
                &settings,
                0.0,
                silence_limit,
                jewel_decay,
                LowFreq::Hz60,
                HighFreq::Khz8,
                HighAttenFreq::Khz10,
            );
            assert_eq!(out, [0.0_f32, 0.0_f32], "Sleeping state must output exact zero");
        }

        // 2. Hard-bypassed on digital silence must also output exact zero (never add dither).
        let mut bypassed = PultecEqp1a {
            power_xfade: 0.0,
            ..Default::default()
        };
        for _ in 0..128 {
            let out = bypassed.process_frame(
                [0.0, 0.0],
                2,
                false,
                true,
                Oversampling::X2,
                &settings,
                0.0,
                silence_limit,
                bypassed.jewel_decay,
                LowFreq::Hz60,
                HighFreq::Khz8,
                HighAttenFreq::Khz10,
            );
            assert_eq!(out, [0.0_f32, 0.0_f32], "Bypassed silence must output exact zero");
        }
    }
}

#[cfg(test)]
mod qa_tests;

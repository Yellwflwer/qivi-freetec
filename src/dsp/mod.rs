pub mod analog_stage;
pub mod calibration;
pub mod oversampling;
pub mod passive_eq;
pub mod vt5_analog;
pub mod vt5_eq;

use crate::params::Oversampling;
use analog_stage::AnalogStageChannel;
use calibration::PASSIVE_INSERTION_LOSS_DB;
use oversampling::{DelayLine, Oversampler2x};
use passive_eq::{PassiveEqChannel, PassiveEqSettings};
use std::f64::consts::PI;
use vt5_analog::Vt5AnalogStage;
use vt5_eq::{Vt5EqSettings, Vt5PassiveEqChannel, VT5_PASSIVE_INSERTION_LOSS_DB};

/// Phase-aligned raised-cosine crossfade helper (`0.0` -> `a`, `1.0` -> `b`) with 0.0 dB
/// mid-fade bump on correlated audio signals.
#[inline(always)]
pub fn smooth_crossfade(a: f64, b: f64, t: f64) -> f64 {
    let w = 0.5 * (1.0 - (PI * t.clamp(0.0, 1.0)).cos());
    a * (1.0 - w) + b * w
}

/// Unified per-channel QIVI FreeTec EQP-1A processor combining linear-phase FIR
/// oversampling with constant 59-sample latency across `1x`, `2x`, and `4x`,
/// Triad HS-56 input transformer, coupled 5-node-to-2x2 ZDF passive EQ, Triad HS-29 1:2
/// interstage + 12AX7/12AU7 tube makeup, Peerless S-217-D output transformer, and subsonic/DC blocker.
#[derive(Debug, Clone)]
pub struct FullChannelDsp {
    sample_rate: f64,
    pub analog: AnalogStageChannel,
    pub passive_eq: PassiveEqChannel,
    os2: Oversampler2x<24>,
    os4: Oversampler2x<12>,
    os4_align_z1: f64,
    os_align_delay: DelayLine<16>,
    eq_bypass_delay: DelayLine<64>,
    insertion_pad_lin: f64,
}

impl FullChannelDsp {
    /// Fixed constant integer latency in host samples across `1x`, `2x`, and `4x`.
    pub const CONSTANT_LATENCY_SAMPLES: u32 = 59;

    pub fn new(host_sample_rate: f64) -> Self {
        let sr = host_sample_rate.max(8_000.0);
        Self {
            sample_rate: sr,
            analog: AnalogStageChannel::new(sr),
            passive_eq: PassiveEqChannel::new(sr),
            os2: Oversampler2x::new(),
            os4: Oversampler2x::new(),
            os4_align_z1: 0.0,
            os_align_delay: DelayLine::new(),
            eq_bypass_delay: DelayLine::new(),
            insertion_pad_lin: 10.0_f64.powf(-PASSIVE_INSERTION_LOSS_DB / 20.0),
        }
    }

    pub fn set_sample_rate(&mut self, host_sample_rate: f64) {
        let sr = host_sample_rate.max(8_000.0);
        self.sample_rate = sr;
        self.analog.set_sample_rate(sr);
        self.passive_eq.set_sample_rate(sr);
        self.reset();
    }

    pub fn reset(&mut self) {
        self.analog.reset();
        self.passive_eq.reset();
        self.reset_oversamplers();
    }

    /// Resets only the oversampling FIR ring buffers and alignment delays while preserving
    /// analog and passive EQ filter states for click-free OS warmup crossfading.
    pub fn reset_oversamplers(&mut self) {
        self.os2.reset();
        self.os4.reset();
        self.os4_align_z1 = 0.0;
        self.os_align_delay.reset();
        self.eq_bypass_delay.reset();
    }

    /// Constant integer host-sample latency (`59` samples across `1x`, `2x`, and `4x`).
    #[inline]
    pub const fn latency_samples(_os: Oversampling) -> u32 {
        Self::CONSTANT_LATENCY_SAMPLES
    }

    /// Evaluates the passive EQ (with inline `eq_in_xfade` and `step_xfade` crossfading)
    /// at oversampled rate `fs_eq`.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn eval_passive(
        passive_eq: &mut PassiveEqChannel,
        mut xfade_eq: Option<&mut PassiveEqChannel>,
        v_in: f64,
        fs_eq: f64,
        pad_lin: f64,
        eq_in_xfade: f64,
        step_xfade: f64,
        settings: &PassiveEqSettings,
        prev_settings: &PassiveEqSettings,
    ) -> f64 {
        // Keep passive EQ reactive state continuously warm even while EQ IN/OUT is bypassed.
        let eq_new = passive_eq.process_at_rate(v_in, fs_eq, settings);
        if eq_in_xfade <= 0.0 {
            return v_in * pad_lin;
        }
        let eq_active = if step_xfade < 1.0 {
            if let Some(ref mut old_eq) = xfade_eq {
                let eq_old = old_eq.process_at_rate(v_in, fs_eq, prev_settings);
                smooth_crossfade(eq_old, eq_new, step_xfade)
            } else {
                eq_new
            }
        } else {
            eq_new
        };

        if eq_in_xfade >= 1.0 {
            eq_active
        } else {
            smooth_crossfade(v_in * pad_lin, eq_active, eq_in_xfade)
        }
    }

    /// Processes one host-rate sample through the complete QIVI FreeTec signal chain.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub fn process_sample(
        &mut self,
        x: f64,
        os: Oversampling,
        eq_in_xfade: f64,
        step_xfade: f64,
        settings: &PassiveEqSettings,
        prev_settings: &PassiveEqSettings,
        mut xfade_eq: Option<&mut PassiveEqChannel>,
        output_trim_db: f64,
    ) -> f64 {
        let pad = self.insertion_pad_lin;
        let y_amp = match os {
            Oversampling::X1 => {
                // 1x analog stages + mandatory 2x linear-phase FIR passive EQ + 12-sample OS alignment (= 59 samples).
                let v_in = self.analog.process_input_at_rate(x, self.sample_rate);
                let delayed_bypass = self
                    .eq_bypass_delay
                    .process(v_in * pad, Oversampler2x::<24>::LATENCY_SAMPLES);

                let fs2 = self.sample_rate * 2.0;
                let [u0, u1] = self.os2.upsample(v_in);
                // Keep both passive EQ capacitors and FIR oversampler warm even while EQ is bypassed.
                let eq0_new = self.passive_eq.process_at_rate(u0, fs2, settings);
                let eq1_new = self.passive_eq.process_at_rate(u1, fs2, settings);
                let (y0, y1) = if eq_in_xfade > 0.0 && step_xfade < 1.0 {
                    if let Some(ref mut old_eq) = xfade_eq {
                        let eq0_old = old_eq.process_at_rate(u0, fs2, prev_settings);
                        let eq1_old = old_eq.process_at_rate(u1, fs2, prev_settings);
                        (
                            smooth_crossfade(eq0_old, eq0_new, step_xfade),
                            smooth_crossfade(eq1_old, eq1_new, step_xfade),
                        )
                    } else {
                        (eq0_new, eq1_new)
                    }
                } else {
                    (eq0_new, eq1_new)
                };
                let eq_out = self.os2.downsample(y0, y1);
                let v_passive = if eq_in_xfade <= 0.0 {
                    delayed_bypass
                } else if eq_in_xfade >= 1.0 {
                    eq_out
                } else {
                    smooth_crossfade(delayed_bypass, eq_out, eq_in_xfade)
                };
                let raw = self.analog.process_post_eq_at_rate(v_passive, self.sample_rate);
                self.os_align_delay.process(raw, 12)
            }
            Oversampling::X2 => {
                // 2x FIR oversampling (47 samples) + 12-sample OS alignment (= 59 samples).
                let fs2 = self.sample_rate * 2.0;
                let [u0, u1] = self.os2.upsample(x);

                let v_in0 = self.analog.process_input_at_rate(u0, fs2);
                let v_p0 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    v_in0,
                    fs2,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let y0 = self.analog.process_post_eq_at_rate(v_p0, fs2);

                let v_in1 = self.analog.process_input_at_rate(u1, fs2);
                let v_p1 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq,
                    v_in1,
                    fs2,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let y1 = self.analog.process_post_eq_at_rate(v_p1, fs2);

                let raw = self.os2.downsample(y0, y1);
                self.os_align_delay.process(raw, 12)
            }
            Oversampling::X4 => {
                // Single os2 (47) -> os4 (11.5) + os4_align_z1 (0.5) = exact 59-sample latency.
                let fs4 = self.sample_rate * 4.0;
                let [u0, u1] = self.os2.upsample(x);

                let [u00, u01] = self.os4.upsample(u0);
                let vin00 = self.analog.process_input_at_rate(u00, fs4);
                let vp00 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    vin00,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o00 = self.analog.process_post_eq_at_rate(vp00, fs4);

                let vin01 = self.analog.process_input_at_rate(u01, fs4);
                let vp01 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    vin01,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o01 = self.analog.process_post_eq_at_rate(vp01, fs4);
                let z0 = self.os4.downsample(o00, o01);

                let [u10, u11] = self.os4.upsample(u1);
                let vin10 = self.analog.process_input_at_rate(u10, fs4);
                let vp10 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    vin10,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o10 = self.analog.process_post_eq_at_rate(vp10, fs4);

                let vin11 = self.analog.process_input_at_rate(u11, fs4);
                let vp11 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq,
                    vin11,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o11 = self.analog.process_post_eq_at_rate(vp11, fs4);
                let z1 = self.os4.downsample(o10, o11);

                let d0 = self.os4_align_z1;
                let d1 = z0;
                self.os4_align_z1 = z1;
                self.os2.downsample(d0, d1)
            }
        };

        self.analog.process_dc_block_and_trim(y_amp, output_trim_db)
    }

    /// Precomputes analog rates, trim, and passive EQ coefficients once per steady-state block.
    #[inline(always)]
    pub fn prepare_steady(
        &mut self,
        os: Oversampling,
        settings: &PassiveEqSettings,
        output_trim_db: f64,
    ) {
        let fs_analog = self.sample_rate * os.factor() as f64;
        let fs_eq = match os {
            Oversampling::X1 => self.sample_rate * 2.0,
            Oversampling::X2 => self.sample_rate * 2.0,
            Oversampling::X4 => self.sample_rate * 4.0,
        };
        self.analog.prepare_steady(fs_analog, output_trim_db);
        self.passive_eq.ensure_coeffs(fs_eq, settings);
    }

    #[inline(always)]
    pub fn process_steady_x1(&mut self, x: f64) -> f64 {
        let v_in = self.analog.process_input_cached(x);
        let _ = self
            .eq_bypass_delay
            .process(v_in * self.insertion_pad_lin, Oversampler2x::<24>::LATENCY_SAMPLES);
        let [u0, u1] = self.os2.upsample(v_in);
        let y0 = self.passive_eq.process_cached(u0);
        let y1 = self.passive_eq.process_cached(u1);
        let eq_out = self.os2.downsample(y0, y1);
        let raw = self.analog.process_post_eq_cached(eq_out);
        let y_amp = self.os_align_delay.process(raw, 12);
        self.analog.process_dc_block_cached(y_amp)
    }

    #[inline(always)]
    pub fn process_steady_x2(&mut self, x: f64) -> f64 {
        let [u0, u1] = self.os2.upsample(x);
        let v_in0 = self.analog.process_input_cached(u0);
        let v_p0 = self.passive_eq.process_cached(v_in0);
        let y0 = self.analog.process_post_eq_cached(v_p0);

        let v_in1 = self.analog.process_input_cached(u1);
        let v_p1 = self.passive_eq.process_cached(v_in1);
        let y1 = self.analog.process_post_eq_cached(v_p1);

        let raw = self.os2.downsample(y0, y1);
        let y_amp = self.os_align_delay.process(raw, 12);
        self.analog.process_dc_block_cached(y_amp)
    }

    #[inline(always)]
    pub fn process_steady_x4(&mut self, x: f64) -> f64 {
        let [u0, u1] = self.os2.upsample(x);

        let [u00, u01] = self.os4.upsample(u0);
        let vp00 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u00));
        let o00 = self.analog.process_post_eq_cached(vp00);
        let vp01 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u01));
        let o01 = self.analog.process_post_eq_cached(vp01);
        let z0 = self.os4.downsample(o00, o01);

        let [u10, u11] = self.os4.upsample(u1);
        let vp10 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u10));
        let o10 = self.analog.process_post_eq_cached(vp10);
        let vp11 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u11));
        let o11 = self.analog.process_post_eq_cached(vp11);
        let z1 = self.os4.downsample(o10, o11);

        let d0 = self.os4_align_z1;
        let d1 = z0;
        self.os4_align_z1 = z1;
        let y_amp = self.os2.downsample(d0, d1);
        self.analog.process_dc_block_cached(y_amp)
    }

    /// Convenience wrapper for steady-state unit tests and calibration CLI (no active crossfades).
    #[inline]
    pub fn process_simple(
        &mut self,
        x: f64,
        os: Oversampling,
        eq_in: bool,
        settings: &PassiveEqSettings,
        output_trim_db: f64,
    ) -> f64 {
        self.process_sample(
            x,
            os,
            if eq_in { 1.0 } else { 0.0 },
            1.0,
            settings,
            settings,
            None,
            output_trim_db,
        )
    }
}

/// Unified per-channel **D.W. Fearn VT-5** processor sharing the exact same `59`-sample
/// constant-latency linear-phase FIR oversampling architecture as `FullChannelDsp`.
#[derive(Debug, Clone)]
pub struct Vt5ChannelDsp {
    sample_rate: f64,
    pub analog: Vt5AnalogStage,
    pub passive_eq: Vt5PassiveEqChannel,
    os2: Oversampler2x<24>,
    os4: Oversampler2x<12>,
    os4_align_z1: f64,
    os_align_delay: DelayLine<16>,
    eq_bypass_delay: DelayLine<64>,
    insertion_pad_lin: f64,
}

impl Vt5ChannelDsp {
    pub const CONSTANT_LATENCY_SAMPLES: u32 = 59;

    pub fn new(host_sample_rate: f64) -> Self {
        let sr = host_sample_rate.max(8_000.0);
        Self {
            sample_rate: sr,
            analog: Vt5AnalogStage::new(sr),
            passive_eq: Vt5PassiveEqChannel::new(sr),
            os2: Oversampler2x::new(),
            os4: Oversampler2x::new(),
            os4_align_z1: 0.0,
            os_align_delay: DelayLine::new(),
            eq_bypass_delay: DelayLine::new(),
            insertion_pad_lin: 10.0_f64.powf(-VT5_PASSIVE_INSERTION_LOSS_DB / 20.0),
        }
    }

    pub fn set_sample_rate(&mut self, host_sample_rate: f64) {
        let sr = host_sample_rate.max(8_000.0);
        self.sample_rate = sr;
        self.analog.set_sample_rate(sr);
        self.passive_eq.set_sample_rate(sr);
        self.reset();
    }

    pub fn reset(&mut self) {
        self.analog.reset();
        self.passive_eq.reset();
        self.reset_oversamplers();
    }

    pub fn reset_oversamplers(&mut self) {
        self.os2.reset();
        self.os4.reset();
        self.os4_align_z1 = 0.0;
        self.os_align_delay.reset();
        self.eq_bypass_delay.reset();
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn eval_passive(
        passive_eq: &mut Vt5PassiveEqChannel,
        mut xfade_eq: Option<&mut Vt5PassiveEqChannel>,
        v_in: f64,
        fs_eq: f64,
        pad_lin: f64,
        eq_in_xfade: f64,
        step_xfade: f64,
        settings: &Vt5EqSettings,
        prev_settings: &Vt5EqSettings,
    ) -> f64 {
        let eq_new = passive_eq.process_at_rate(v_in, fs_eq, settings);
        if eq_in_xfade <= 0.0 {
            return v_in * pad_lin;
        }
        let eq_active = if step_xfade < 1.0 {
            if let Some(ref mut old_eq) = xfade_eq {
                let eq_old = old_eq.process_at_rate(v_in, fs_eq, prev_settings);
                smooth_crossfade(eq_old, eq_new, step_xfade)
            } else {
                eq_new
            }
        } else {
            eq_new
        };

        if eq_in_xfade >= 1.0 {
            eq_active
        } else {
            smooth_crossfade(v_in * pad_lin, eq_active, eq_in_xfade)
        }
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub fn process_sample(
        &mut self,
        x: f64,
        os: Oversampling,
        eq_in_xfade: f64,
        step_xfade: f64,
        settings: &Vt5EqSettings,
        prev_settings: &Vt5EqSettings,
        mut xfade_eq: Option<&mut Vt5PassiveEqChannel>,
        input_db: f64,
        output_trim_db: f64,
    ) -> f64 {
        let pad = self.insertion_pad_lin;
        let y_amp = match os {
            Oversampling::X1 => {
                let v_in = self.analog.process_input_at_rate(x, self.sample_rate, input_db);
                let delayed_bypass = self
                    .eq_bypass_delay
                    .process(v_in * pad, Oversampler2x::<24>::LATENCY_SAMPLES);

                let fs2 = self.sample_rate * 2.0;
                let [u0, u1] = self.os2.upsample(v_in);
                let eq0_new = self.passive_eq.process_at_rate(u0, fs2, settings);
                let eq1_new = self.passive_eq.process_at_rate(u1, fs2, settings);
                let (y0, y1) = if eq_in_xfade > 0.0 && step_xfade < 1.0 {
                    if let Some(ref mut old_eq) = xfade_eq {
                        let eq0_old = old_eq.process_at_rate(u0, fs2, prev_settings);
                        let eq1_old = old_eq.process_at_rate(u1, fs2, prev_settings);
                        (
                            smooth_crossfade(eq0_old, eq0_new, step_xfade),
                            smooth_crossfade(eq1_old, eq1_new, step_xfade),
                        )
                    } else {
                        (eq0_new, eq1_new)
                    }
                } else {
                    (eq0_new, eq1_new)
                };
                let eq_out = self.os2.downsample(y0, y1);
                let v_passive = if eq_in_xfade <= 0.0 {
                    delayed_bypass
                } else if eq_in_xfade >= 1.0 {
                    eq_out
                } else {
                    smooth_crossfade(delayed_bypass, eq_out, eq_in_xfade)
                };
                let raw = self.analog.process_post_eq_at_rate(v_passive, self.sample_rate);
                self.os_align_delay.process(raw, 12)
            }
            Oversampling::X2 => {
                let fs2 = self.sample_rate * 2.0;
                let [u0, u1] = self.os2.upsample(x);

                let v_in0 = self.analog.process_input_at_rate(u0, fs2, input_db);
                let v_p0 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    v_in0,
                    fs2,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let y0 = self.analog.process_post_eq_at_rate(v_p0, fs2);

                let v_in1 = self.analog.process_input_at_rate(u1, fs2, input_db);
                let v_p1 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq,
                    v_in1,
                    fs2,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let y1 = self.analog.process_post_eq_at_rate(v_p1, fs2);

                let raw = self.os2.downsample(y0, y1);
                self.os_align_delay.process(raw, 12)
            }
            Oversampling::X4 => {
                let fs4 = self.sample_rate * 4.0;
                let [u0, u1] = self.os2.upsample(x);

                let [u00, u01] = self.os4.upsample(u0);
                let vin00 = self.analog.process_input_at_rate(u00, fs4, input_db);
                let vp00 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    vin00,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o00 = self.analog.process_post_eq_at_rate(vp00, fs4);

                let vin01 = self.analog.process_input_at_rate(u01, fs4, input_db);
                let vp01 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    vin01,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o01 = self.analog.process_post_eq_at_rate(vp01, fs4);
                let z0 = self.os4.downsample(o00, o01);

                let [u10, u11] = self.os4.upsample(u1);
                let vin10 = self.analog.process_input_at_rate(u10, fs4, input_db);
                let vp10 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq.as_deref_mut(),
                    vin10,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o10 = self.analog.process_post_eq_at_rate(vp10, fs4);

                let vin11 = self.analog.process_input_at_rate(u11, fs4, input_db);
                let vp11 = Self::eval_passive(
                    &mut self.passive_eq,
                    xfade_eq,
                    vin11,
                    fs4,
                    pad,
                    eq_in_xfade,
                    step_xfade,
                    settings,
                    prev_settings,
                );
                let o11 = self.analog.process_post_eq_at_rate(vp11, fs4);
                let z1 = self.os4.downsample(o10, o11);

                let d0 = self.os4_align_z1;
                let d1 = z0;
                self.os4_align_z1 = z1;
                self.os2.downsample(d0, d1)
            }
        };

        self.analog.process_dc_block_and_trim(y_amp, output_trim_db)
    }

    /// Precomputes analog rates, drive/trim, and passive LCR EQ coefficients once per block.
    #[inline(always)]
    pub fn prepare_steady(
        &mut self,
        os: Oversampling,
        settings: &Vt5EqSettings,
        input_db: f64,
        output_trim_db: f64,
    ) {
        let fs_analog = self.sample_rate * os.factor() as f64;
        let fs_eq = match os {
            Oversampling::X1 => self.sample_rate * 2.0,
            Oversampling::X2 => self.sample_rate * 2.0,
            Oversampling::X4 => self.sample_rate * 4.0,
        };
        self.analog
            .prepare_steady(fs_analog, input_db, output_trim_db);
        self.passive_eq.ensure_coeffs(fs_eq, settings);
    }

    #[inline(always)]
    pub fn process_steady_x1(&mut self, x: f64) -> f64 {
        let v_in = self.analog.process_input_cached(x);
        let _ = self
            .eq_bypass_delay
            .process(v_in * self.insertion_pad_lin, Oversampler2x::<24>::LATENCY_SAMPLES);
        let [u0, u1] = self.os2.upsample(v_in);
        let y0 = self.passive_eq.process_cached(u0);
        let y1 = self.passive_eq.process_cached(u1);
        let eq_out = self.os2.downsample(y0, y1);
        let raw = self.analog.process_post_eq_at_rate(eq_out, self.sample_rate);
        let y_amp = self.os_align_delay.process(raw, 12);
        self.analog.process_dc_block_cached(y_amp)
    }

    #[inline(always)]
    pub fn process_steady_x2(&mut self, x: f64) -> f64 {
        let fs2 = self.sample_rate * 2.0;
        let [u0, u1] = self.os2.upsample(x);
        let v_in0 = self.analog.process_input_cached(u0);
        let v_p0 = self.passive_eq.process_cached(v_in0);
        let y0 = self.analog.process_post_eq_at_rate(v_p0, fs2);

        let v_in1 = self.analog.process_input_cached(u1);
        let v_p1 = self.passive_eq.process_cached(v_in1);
        let y1 = self.analog.process_post_eq_at_rate(v_p1, fs2);

        let raw = self.os2.downsample(y0, y1);
        let y_amp = self.os_align_delay.process(raw, 12);
        self.analog.process_dc_block_cached(y_amp)
    }

    #[inline(always)]
    pub fn process_steady_x4(&mut self, x: f64) -> f64 {
        let fs4 = self.sample_rate * 4.0;
        let [u0, u1] = self.os2.upsample(x);

        let [u00, u01] = self.os4.upsample(u0);
        let vp00 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u00));
        let o00 = self.analog.process_post_eq_at_rate(vp00, fs4);
        let vp01 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u01));
        let o01 = self.analog.process_post_eq_at_rate(vp01, fs4);
        let z0 = self.os4.downsample(o00, o01);

        let [u10, u11] = self.os4.upsample(u1);
        let vp10 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u10));
        let o10 = self.analog.process_post_eq_at_rate(vp10, fs4);
        let vp11 = self
            .passive_eq
            .process_cached(self.analog.process_input_cached(u11));
        let o11 = self.analog.process_post_eq_at_rate(vp11, fs4);
        let z1 = self.os4.downsample(o10, o11);

        let d0 = self.os4_align_z1;
        let d1 = z0;
        self.os4_align_z1 = z1;
        let y_amp = self.os2.downsample(d0, d1);
        self.analog.process_dc_block_cached(y_amp)
    }

    #[inline]
    pub fn process_simple(
        &mut self,
        x: f64,
        os: Oversampling,
        eq_in: bool,
        settings: &Vt5EqSettings,
        input_db: f64,
        output_trim_db: f64,
    ) -> f64 {
        self.process_sample(
            x,
            os,
            if eq_in { 1.0 } else { 0.0 },
            1.0,
            settings,
            settings,
            None,
            input_db,
            output_trim_db,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_channel_exact_latency_across_os_modes() {
        let flat = PassiveEqSettings::default();
        for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
            assert_eq!(FullChannelDsp::latency_samples(os), 59);
            let mut dsp = FullChannelDsp::new(48_000.0);
            let mut peak_idx = 0usize;
            let mut peak_val = 0.0_f64;
            for i in 0..128 {
                let x = if i == 0 { 0.1 } else { 0.0 };
                let y = dsp.process_simple(x, os, true, &flat, 0.0);
                if y.abs() > peak_val {
                    peak_val = y.abs();
                    peak_idx = i;
                }
            }
            assert_eq!(
                peak_idx, 59,
                "Expected constant impulse peak at sample 59 for {os:?}, got {peak_idx}"
            );
        }
    }

    #[test]
    fn five_minute_stability_stress_test() {
        const SR: f64 = 48_000.0;
        const BLOCK_SIZE: usize = 512;
        const TOTAL_SAMPLES: usize = 14_400_000; // 5 minutes @ 48 kHz
        const SILENCE_LIMIT: usize = 48_000; // 1.0 second auto-sleep threshold
        const XFADE_INC: f64 = 1.0 / (0.010 * SR);

        let mut channels = [FullChannelDsp::new(SR), FullChannelDsp::new(SR)];
        let mut xfade_eq = [PassiveEqChannel::new(SR), PassiveEqChannel::new(SR)];
        let mut dry_delay = [DelayLine::<128>::new(), DelayLine::<128>::new()];

        let mut settings = PassiveEqSettings {
            low_freq_hz: 60.0,
            low_boost: 4.0,
            low_atten: 4.0,
            high_freq_hz: 8_000.0,
            high_boost: 5.0,
            bandwidth: 8.0,
            high_atten: 5.0,
            high_atten_freq_hz: 10_000.0,
        };
        let mut prev_settings = settings;

        let mut os = Oversampling::X2;
        let mut power_on = true;
        let mut eq_in = true;
        let mut power_xfade = 1.0_f64;
        let mut eq_in_xfade = 1.0_f64;
        let mut step_xfade = 1.0_f64;
        let mut silence_samples = 0usize;
        let mut is_sleeping = false;
        let mut sleep_entries = 0usize;
        let mut wake_events = 0usize;

        let hot_amp = 10.0_f64.powf(-3.0 / 20.0); // -3 dBFS
        let mut sample_idx = 0usize;
        let num_blocks = TOTAL_SAMPLES / BLOCK_SIZE;

        for block in 0..num_blocks {
            let cycle_pos = block % 562;

            if block % 140 == 0 {
                prev_settings = settings;
                settings.low_freq_hz = match (block / 140) % 4 {
                    0 => 20.0,
                    1 => 30.0,
                    2 => 60.0,
                    _ => 100.0,
                };
                settings.high_freq_hz = match (block / 140) % 4 {
                    0 => 3_000.0,
                    1 => 8_000.0,
                    2 => 12_000.0,
                    _ => 16_000.0,
                };
                settings.high_atten_freq_hz = match (block / 140) % 3 {
                    0 => 5_000.0,
                    1 => 10_000.0,
                    _ => 20_000.0,
                };
                os = match (block / 140) % 3 {
                    0 => Oversampling::X1,
                    1 => Oversampling::X2,
                    _ => Oversampling::X4,
                };
                eq_in = (block / 280) % 5 != 4;
                power_on = (block / 420) % 7 != 6;
                xfade_eq[0] = channels[0].passive_eq.clone();
                xfade_eq[1] = channels[1].passive_eq.clone();
                step_xfade = 0.0;
            }

            let latency = FullChannelDsp::latency_samples(os) as usize;

            for i in 0..BLOCK_SIZE {
                let target_power = if power_on { 1.0 } else { 0.0 };
                power_xfade = if (target_power - power_xfade).abs() <= XFADE_INC {
                    target_power
                } else if target_power > power_xfade {
                    power_xfade + XFADE_INC
                } else {
                    power_xfade - XFADE_INC
                };

                let target_eq = if eq_in { 1.0 } else { 0.0 };
                eq_in_xfade = if (target_eq - eq_in_xfade).abs() <= XFADE_INC {
                    target_eq
                } else if target_eq > eq_in_xfade {
                    eq_in_xfade + XFADE_INC
                } else {
                    eq_in_xfade - XFADE_INC
                };

                if step_xfade < 1.0 {
                    step_xfade = (step_xfade + XFADE_INC).min(1.0);
                }

                let (in_l, in_r) = if (180..368).contains(&cycle_pos) {
                    (0.0, 0.0)
                } else if cycle_pos >= 368 {
                    let imp = if i == 0 { 0.9 } else { 0.0 };
                    (imp, -imp)
                } else {
                    let s_l =
                        hot_amp * (2.0 * std::f64::consts::PI * 997.0 * sample_idx as f64 / SR).sin();
                    let s_r =
                        hot_amp * (2.0 * std::f64::consts::PI * 3_137.0 * sample_idx as f64 / SR).sin();
                    (s_l, s_r)
                };

                let max_in = in_l.abs().max(in_r.abs());
                if max_in > 1e-12 {
                    if is_sleeping {
                        wake_events += 1;
                    }
                    silence_samples = 0;
                    is_sleeping = false;
                } else {
                    silence_samples = silence_samples.saturating_add(1);
                    if silence_samples >= SILENCE_LIMIT && !is_sleeping {
                        is_sleeping = true;
                        sleep_entries += 1;
                    }
                }

                if !is_sleeping {
                    let dry = [in_l, in_r];
                    for ch in 0..2 {
                        let dry_al = dry_delay[ch].process(dry[ch], latency);
                        let out = if power_xfade <= 0.0 {
                            dry_al
                        } else {
                            let xf = if step_xfade < 1.0 {
                                Some(&mut xfade_eq[ch])
                            } else {
                                None
                            };
                            let wet = channels[ch].process_sample(
                                dry[ch],
                                os,
                                eq_in_xfade,
                                step_xfade,
                                &settings,
                                &prev_settings,
                                xf,
                                0.0,
                            );
                            if power_xfade >= 1.0 {
                                wet
                            } else {
                                smooth_crossfade(dry_al, wet, power_xfade)
                            }
                        };
                        assert!(
                            out.is_finite() && out.abs() < 16.0,
                            "Unstable output at sample {sample_idx} ch {ch}: {out}"
                        );
                    }
                }

                sample_idx += 1;
            }
        }

        assert_eq!(sample_idx, TOTAL_SAMPLES);
        assert!(
            sleep_entries > 10 && wake_events > 10,
            "Expected sleep/wake transitions"
        );

        let mut recovery_ch = FullChannelDsp::new(SR);
        let y_nan = recovery_ch.process_simple(f64::NAN, Oversampling::X2, true, &settings, 0.0);
        let y_inf =
            recovery_ch.process_simple(f64::INFINITY, Oversampling::X2, true, &settings, 0.0);
        assert!(y_nan.is_finite() && y_inf.is_finite());
        for _ in 0..512 {
            let y_ok = recovery_ch.process_simple(0.1, Oversampling::X2, true, &settings, 0.0);
            assert!(y_ok.is_finite());
        }
    }
}

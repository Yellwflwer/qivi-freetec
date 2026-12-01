//! Double-precision (`f64`) dual-mono coupled passive EQP-1A network.
//!
//! Implements the exact 1951 Pulse Techniques EQP-1A 5-node passive schematic reduced
//! algebraically to a singularity-free 2x2 Trapezoidal MNA/ZDF system for `(V_A, V_B)`
//! with static coefficient caching and `< 1e-25` denormal sanitization.

use crate::dsp::calibration::{
    high_atten_rc_for_tap, rlc_z_char_for_kcs, LOW_ATTEN_CAP_SCALE, LOW_ATTEN_R_MAX,
    LOW_BOOST_CAP_SCALE, LOW_BOOST_R_MAX, PASSIVE_R_12K, PASSIVE_R_BW_POT, PASSIVE_R_DCR,
    PASSIVE_R_HA_POT, PASSIVE_R_HB_POT,
};
use crate::params::{
    allen_bradley_audio_taper, audio_taper_100k, bandwidth_taper, high_boost_taper, linear_taper,
};
use std::f64::consts::PI;

/// Sanitizes non-finite and subnormal (`< 1e-25`) state values safely back to `0.0`.
#[inline(always)]
fn sanitize_state(v: f64) -> f64 {
    let a = v.abs();
    if (1e-25..f64::INFINITY).contains(&a) {
        v
    } else {
        0.0
    }
}

/// Snapshot of smoothed EQ parameters for one sample (or block).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PassiveEqSettings {
    pub low_freq_hz: f64,
    pub low_boost: f32,
    pub low_atten: f32,
    pub high_freq_hz: f64,
    pub high_boost: f32,
    pub bandwidth: f32,
    pub high_atten: f32,
    pub high_atten_freq_hz: f64,
}

impl Default for PassiveEqSettings {
    fn default() -> Self {
        Self {
            low_freq_hz: 60.0,
            low_boost: 0.0,
            low_atten: 0.0,
            high_freq_hz: 8_000.0,
            high_boost: 0.0,
            bandwidth: 5.0,
            high_atten: 0.0,
            high_atten_freq_hz: 10_000.0,
        }
    }
}

/// Cached 5-node-to-2x2 Trapezoidal Companion-Model coefficients for `PassiveEqChannel`.
#[derive(Debug, Clone, Copy, Default)]
struct PassiveEqCoeffs {
    // High Boost 10k Linear bridge + Tapped RLC (V_in <-> V_whb <-> V_A)
    r1: f64,
    z_hb_par: f64,
    g_hb: f64,
    k_hb: f64,
    g_rlc: f64,
    rl: f64,
    rc: f64,
    // High Atten 1k Linear pot + 82 ohm + C_HA (V_A <-> V_wha <-> V_B)
    r3: f64,
    z_ha_par: f64,
    g_ha: f64,
    k_ha: f64,
    rc_ha: f64,
    g_ha_rc: f64,
    // Coupled Low Atten 100k Log || C_LA + 12k (V_A <-> V_out <-> V_B)
    r_la: f64,
    g_cla: f64,
    g_la_br: f64,
    k_la: f64,
    // Low Boost R_lb || C_LB (V_B <-> GND)
    r_lb: f64,
    g_clb: f64,
    z_lb: f64,
    // Closed-form 2x2 Cramer matrix entries & determinant for (V_A, V_B)
    a11: f64,
    a12: f64,
    a21: f64,
    a22: f64,
    inv_det: f64,
}

impl PassiveEqCoeffs {
    fn compute(fs: f64, s: &PassiveEqSettings) -> Self {
        let nyquist_guard = 0.45 * fs;
        let cps = s.low_freq_hz.max(10.0);

        // 1. High Boost 10 kΩ Linear Pot Bridge + Tapped RLC (V_in <-> V_whb <-> V_A)
        let b = high_boost_taper(s.high_boost);
        let bw = bandwidth_taper(s.bandwidth);
        let r1 = (1.0 - b) * PASSIVE_R_HB_POT;
        let r2 = b * PASSIVE_R_HB_POT;
        let r_s = bw * PASSIVE_R_BW_POT + PASSIVE_R_DCR;

        let f_hf = s.high_freq_hz.clamp(200.0, nyquist_guard);
        let w0 = 2.0 * fs * (PI * f_hf / fs).tan();
        let l = rlc_z_char_for_kcs(f_hf) / w0;
        let c_hb = 1.0 / (w0 * w0 * l);
        let rl = 2.0 * fs * l;
        let rc = 1.0 / (2.0 * fs * c_hb);
        let g_rlc = 1.0 / (r_s + rl + rc);

        let z_hb_par = if r2 > 0.0 {
            r2 / (1.0 + r2 * g_rlc)
        } else {
            0.0
        };
        let g_hb = 1.0 / (r1 + z_hb_par);
        let k_hb = g_hb * z_hb_par;

        // 2. High Atten 1 kΩ Linear Pot + Per-Tap R_HA_SER + Per-Tap C_HA (V_A <-> V_wha <-> V_B)
        let h = linear_taper(s.high_atten);
        let r3 = (1.0 - h) * PASSIVE_R_HA_POT;
        let r4 = h * PASSIVE_R_HA_POT;
        let f_ha_sel = s.high_atten_freq_hz.clamp(500.0, nyquist_guard);
        let (c_ha_nom, r_ha_ser) = high_atten_rc_for_tap(f_ha_sel);
        // Pre-warp C_HA at f_ha_sel so bilinear warping stays consistent between 2x and 4x OS.
        let x_ha = PI * f_ha_sel / fs;
        let c_ha = c_ha_nom * (x_ha / x_ha.tan());
        let rc_ha = 1.0 / (2.0 * fs * c_ha);
        let g_ha_rc = 1.0 / (r_ha_ser + rc_ha);

        let z_ha_par = if r4 > 0.0 {
            r4 / (1.0 + r4 * g_ha_rc)
        } else {
            0.0
        };
        let g_ha = 1.0 / (r3 + z_ha_par);
        let k_ha = g_ha * z_ha_par;

        // 3. Coupled Low Atten 100 kΩ Log || C_LA + 12 kΩ (V_A <-> V_out <-> V_B, unloaded high-Z V_out)
        let r_la = audio_taper_100k(s.low_atten) * LOW_ATTEN_R_MAX;
        let c_la = LOW_ATTEN_CAP_SCALE / cps;
        let g_cla = 2.0 * fs * c_la;
        let z_la = if r_la > 0.0 {
            r_la / (1.0 + r_la * g_cla)
        } else {
            0.0
        };
        let g_la_br = 1.0 / (PASSIVE_R_12K + z_la);
        let k_la = g_la_br * z_la;

        let g_ab = g_ha + g_la_br;

        // 4. Low Boost 10 kΩ Audio/Log Rheostat + C_LB (V_B <-> GND)
        let r_lb = allen_bradley_audio_taper(s.low_boost) * LOW_BOOST_R_MAX;
        let c_lb = LOW_BOOST_CAP_SCALE / cps;
        let g_clb = 2.0 * fs * c_lb;
        let z_lb = if r_lb > 0.0 {
            r_lb / (1.0 + r_lb * g_clb)
        } else {
            0.0
        };

        // 5. Exact 2x2 Closed-Form MNA Conductance Matrix for (V_A, V_B)
        let a11 = g_hb + g_ab;
        let a12 = -g_ab;
        let a21 = -z_lb * g_ab;
        let a22 = 1.0 + z_lb * g_ab;
        let inv_det = 1.0 / (a11 * a22 - a12 * a21);

        Self {
            r1,
            z_hb_par,
            g_hb,
            k_hb,
            g_rlc,
            rl,
            rc,
            r3,
            z_ha_par,
            g_ha,
            k_ha,
            rc_ha,
            g_ha_rc,
            r_la,
            g_cla,
            g_la_br,
            k_la,
            r_lb,
            g_clb,
            z_lb,
            a11,
            a12,
            a21,
            a22,
            inv_det,
        }
    }
}

/// Single-channel coupled passive EQP-1A state.
#[derive(Debug, Clone)]
pub struct PassiveEqChannel {
    // Trapezoidal companion-model reactive states:
    // low-atten cap, low-boost cap, high-boost inductor, high-boost cap, high-atten cap.
    s_la: f64,
    s_lb: f64,
    s_l: f64,
    s_chf: f64,
    s_ha: f64,
    // Coefficient cache:
    cached_fs: f64,
    cached_settings: PassiveEqSettings,
    coeffs: PassiveEqCoeffs,
}

impl PassiveEqChannel {
    pub fn new(_host_sample_rate: f64) -> Self {
        Self {
            s_la: 0.0,
            s_lb: 0.0,
            s_l: 0.0,
            s_chf: 0.0,
            s_ha: 0.0,
            cached_fs: -1.0,
            cached_settings: PassiveEqSettings::default(),
            coeffs: PassiveEqCoeffs::default(),
        }
    }

    pub fn set_sample_rate(&mut self, _host_sample_rate: f64) {
        self.cached_fs = -1.0;
        self.reset();
    }

    pub fn reset(&mut self) {
        self.s_la = 0.0;
        self.s_lb = 0.0;
        self.s_l = 0.0;
        self.s_chf = 0.0;
        self.s_ha = 0.0;
    }

    /// Updates cached ZDF/MNA coefficients when sample rate or settings change.
    #[inline(always)]
    pub fn ensure_coeffs(&mut self, fs: f64, s: &PassiveEqSettings) {
        if fs != self.cached_fs || *s != self.cached_settings {
            self.coeffs = PassiveEqCoeffs::compute(fs, s);
            self.cached_fs = fs;
            self.cached_settings = *s;
        }
    }

    /// Solves one sample using the already-cached passive EQ coefficients.
    #[inline(always)]
    pub fn process_cached(&mut self, x: f64) -> f64 {
        let x = sanitize_state(x);
        let c = &self.coeffs;

        // 1. Companion-model history currents and closed-form 2x2 solve for (V_A, V_B).
        let i_h_rlc = c.g_rlc * (self.s_l - self.s_chf);
        let i_h_ha = -c.g_ha_rc * self.s_ha;
        let i_h_ab = c.k_ha * i_h_ha - c.k_la * self.s_la;

        let b1 = c.g_hb * x + c.k_hb * i_h_rlc - i_h_ab;
        let b2 = c.z_lb * (i_h_ab + self.s_lb);
        let v_a = (b1 * c.a22 - c.a12 * b2) * c.inv_det;
        let v_b = (c.a11 * b2 - b1 * c.a21) * c.inv_det;

        // 2. Unloaded output voltage at 12 kΩ / Low Atten junction.
        let i_la = c.g_la_br * (v_a - v_b) - c.k_la * self.s_la;
        let v_out = v_b + PASSIVE_R_12K * i_la;

        // 3. Exact Trapezoidal companion state updates for all 5 reactive elements.
        let v_whb = c.g_hb * (c.z_hb_par * x + c.r1 * v_a - c.r1 * c.z_hb_par * i_h_rlc);
        let i_rlc = c.g_rlc * (v_whb - v_a + self.s_l - self.s_chf);
        self.s_l = sanitize_state(2.0 * c.rl * i_rlc - self.s_l);
        self.s_chf = sanitize_state(2.0 * c.rc * i_rlc + self.s_chf);

        let v_wha = c.g_ha * (c.z_ha_par * v_a + c.r3 * v_b - c.r3 * c.z_ha_par * i_h_ha);
        let i_rc = c.g_ha_rc * (v_wha - v_b - self.s_ha);
        self.s_ha = sanitize_state(2.0 * c.rc_ha * i_rc + self.s_ha);

        self.s_la = if c.r_la > 1e-9 {
            sanitize_state(2.0 * c.g_cla * (v_a - v_out) - self.s_la)
        } else {
            0.0
        };

        self.s_lb = if c.r_lb > 1e-9 {
            sanitize_state(2.0 * c.g_clb * v_b - self.s_lb)
        } else {
            0.0
        };

        if v_out.is_finite() {
            sanitize_state(v_out)
        } else {
            self.reset();
            0.0
        }
    }

    /// Solves one sample of the authentic 1951 5-node-to-2x2 (`V_A`, `V_B`) coupled
    /// passive EQP-1A schematic at sample rate `fs` using Trapezoidal MNA/ZDF integration.
    /// Output naturally includes the `-21.462155 dB` passive divider insertion loss.
    #[inline(always)]
    pub fn process_at_rate(&mut self, x: f64, fs: f64, s: &PassiveEqSettings) -> f64 {
        self.ensure_coeffs(fs, s);
        self.process_cached(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::calibration::PASSIVE_INSERTION_LOSS_DB;
    use crate::dsp::oversampling::Oversampler2x;
    use crate::dsp::FullChannelDsp;
    use crate::params::Oversampling;

    /// Measures steady-state RMS magnitude (in dB, compensated for insertion loss)
    /// of a sine wave at `freq_hz` through `PassiveEqChannel` with local 2x FIR anti-cramping.
    fn measure_mag_db(freq_hz: f64, sample_rate: f64, settings: &PassiveEqSettings) -> f64 {
        let mut ch = PassiveEqChannel::new(sample_rate);
        let mut os2 = Oversampler2x::<24>::new();
        let fs_2x = sample_rate * 2.0;
        let total_samples = (sample_rate * 0.5) as usize;
        let settle_samples = (sample_rate * 0.25) as usize;

        let mut out_sq_sum = 0.0;
        let mut in_sq_sum = 0.0;
        let mut count = 0usize;

        for n in 0..total_samples {
            let x = (2.0 * PI * freq_hz * n as f64 / sample_rate).sin();
            let [u0, u1] = os2.upsample(x);
            let y0 = ch.process_at_rate(u0, fs_2x, settings);
            let y1 = ch.process_at_rate(u1, fs_2x, settings);
            let y = os2.downsample(y0, y1);
            assert!(y.is_finite(), "Non-finite output at sample {n}: {y}");
            if n >= settle_samples {
                in_sq_sum += x * x;
                out_sq_sum += y * y;
                count += 1;
            }
        }

        let in_rms = (in_sq_sum / count as f64).sqrt();
        let out_rms = (out_sq_sum / count as f64).sqrt();
        let gain_db = 20.0 * (out_rms / in_rms).log10();
        gain_db + PASSIVE_INSERTION_LOSS_DB
    }

    /// Measures steady-state RMS magnitude (in dB) through the full QIVI FreeTec DSP chain
    /// at `-18 dBFS`.
    fn measure_full_chain_db(
        freq_hz: f64,
        sample_rate: f64,
        os: Oversampling,
        settings: &PassiveEqSettings,
    ) -> f64 {
        let mut dsp = FullChannelDsp::new(sample_rate);
        let amp = 10.0_f64.powf(-18.0 / 20.0);
        let total_samples = (sample_rate * 0.5) as usize;
        let settle_samples = (sample_rate * 0.25) as usize;

        let mut in_sq = 0.0;
        let mut out_sq = 0.0;
        let mut count = 0usize;

        for n in 0..total_samples {
            let x = amp * (2.0 * PI * freq_hz * n as f64 / sample_rate).sin();
            let y = dsp.process_simple(x, os, true, settings, 0.0);
            assert!(y.is_finite(), "Non-finite full-chain output at {n}: {y}");
            if n >= settle_samples {
                in_sq += x * x;
                out_sq += y * y;
                count += 1;
            }
        }

        let in_rms = (in_sq / count as f64).sqrt();
        let out_rms = (out_sq / count as f64).sqrt();
        20.0 * (out_rms / in_rms).log10()
    }

    #[test]
    fn flat_response_matches_insertion_loss() {
        let s = PassiveEqSettings::default();
        for &f in &[20.0, 100.0, 1_000.0, 10_000.0, 20_000.0] {
            let db = measure_mag_db(f, 48_000.0, &s);
            assert!(
                db.abs() < 0.05,
                "Expected ~0 dB relative at {f} Hz when flat, got {db:.4} dB"
            );
        }
    }

    #[test]
    fn low_boost_5_lifts_bass() {
        let s = PassiveEqSettings {
            low_freq_hz: 60.0,
            low_boost: 5.0,
            ..Default::default()
        };
        let db_40 = measure_mag_db(40.0, 48_000.0, &s);
        let db_10k = measure_mag_db(10_000.0, 48_000.0, &s);
        assert!(
            db_40 > 3.0 && db_40 < 12.0,
            "Expected Low Boost = 5 at 40 Hz to lift +3..+12 dB, got {db_40:.2} dB"
        );
        assert!(db_10k.abs() < 0.25, "10 kHz should stay flat, got {db_10k:.2} dB");
    }

    #[test]
    fn low_atten_5_cuts_bass() {
        let s = PassiveEqSettings {
            low_freq_hz: 60.0,
            low_atten: 5.0,
            ..Default::default()
        };
        let db_40 = measure_mag_db(40.0, 48_000.0, &s);
        let db_10k = measure_mag_db(10_000.0, 48_000.0, &s);
        assert!(
            db_40 < -2.0 && db_40 > -15.0,
            "Expected Low Atten = 5 at 40 Hz to cut -2..-15 dB, got {db_40:.2} dB"
        );
        assert!(db_10k.abs() < 0.40, "10 kHz should stay near flat, got {db_10k:.2} dB");
    }

    #[test]
    fn pultec_low_end_trick_boost_5_atten_5() {
        let s = PassiveEqSettings {
            low_freq_hz: 60.0,
            low_boost: 5.0,
            low_atten: 5.0,
            ..Default::default()
        };
        let db_40 = measure_mag_db(40.0, 48_000.0, &s);
        let db_700 = measure_mag_db(700.0, 48_000.0, &s);
        let db_10k = measure_mag_db(10_000.0, 48_000.0, &s);

        assert!(
            db_40 > 0.5,
            "Expected tight bass lift at 40 Hz (> +0.5 dB), got {db_40:.2} dB"
        );
        assert!(
            db_700 < -0.5,
            "Expected lower-mid resonant dip at 700 Hz (< -0.5 dB), got {db_700:.2} dB"
        );
        assert!(
            db_40 > db_700 + 2.0,
            "Expected clear Pultec contour (40 Hz {db_40:.2} dB > 700 Hz {db_700:.2} dB)"
        );
        assert!(db_10k.abs() < 0.35, "10 kHz should stay near 0 dB, got {db_10k:.2} dB");
    }

    #[test]
    fn high_boost_7_sharp_vs_broad() {
        let sharp = PassiveEqSettings {
            high_freq_hz: 8_000.0,
            high_boost: 7.0,
            bandwidth: 0.0,
            ..Default::default()
        };
        let broad = PassiveEqSettings {
            high_freq_hz: 8_000.0,
            high_boost: 7.0,
            bandwidth: 10.0,
            ..Default::default()
        };

        let sharp_peak = measure_mag_db(8_000.0, 48_000.0, &sharp);
        let broad_peak = measure_mag_db(8_000.0, 48_000.0, &broad);

        let sharp_skirt = measure_mag_db(2_500.0, 48_000.0, &sharp);
        let broad_skirt = measure_mag_db(2_500.0, 48_000.0, &broad);

        assert!(
            sharp_peak > broad_peak + 2.0,
            "Sharp peak ({sharp_peak:.2} dB) must be significantly taller than Broad ({broad_peak:.2} dB)"
        );
        assert!(
            broad_skirt > sharp_skirt,
            "Broad skirt at 2.5 kHz ({broad_skirt:.2} dB) should be wider/higher than Sharp ({sharp_skirt:.2} dB)"
        );
    }

    #[test]
    fn broad_high_boost_10_reaches_hardware_authority() {
        let broad_max = PassiveEqSettings {
            high_freq_hz: 8_000.0,
            high_boost: 10.0,
            bandwidth: 10.0,
            ..Default::default()
        };
        let peak_8k = measure_mag_db(8_000.0, 48_000.0, &broad_max);
        assert!(
            (10.45..=11.20).contains(&peak_8k),
            "Broad High Boost = 10 should reach calibrated UADx authority +10.45..=+11.20 dB (target +10.82 dB), got {peak_8k:+.2} dB"
        );
    }

    #[test]
    fn high_freq_16k_at_44k1_no_cramping_or_nan() {
        let s = PassiveEqSettings {
            high_freq_hz: 16_000.0,
            high_boost: 8.0,
            bandwidth: 2.0,
            ..Default::default()
        };
        let peak_16k = measure_mag_db(16_000.0, 44_100.0, &s);
        assert!(
            peak_16k > 6.5,
            "16 kHz peak at 44.1 kHz should remain strong with 2x internal oversampling, got {peak_16k:.2} dB"
        );
    }

    #[test]
    fn uadx_flat_test_20hz_to_20khz() {
        let flat = PassiveEqSettings::default();
        let db_1k = measure_full_chain_db(1_000.0, 48_000.0, Oversampling::X2, &flat);
        assert!(
            (db_1k - 1.144).abs() <= 0.10,
            "Flat 1 kHz must be +1.144 ±0.10 dB, got {db_1k:+.3} dB"
        );

        let db_20k = measure_full_chain_db(20_000.0, 48_000.0, Oversampling::X2, &flat);
        assert!(
            (db_20k - 0.810).abs() <= 0.15,
            "Flat 20 kHz must be +0.810 ±0.15 dB, got {db_20k:+.3} dB"
        );

        let db_20k_rel = db_20k - db_1k;
        assert!(
            (db_20k_rel - (-0.333)).abs() <= 0.10,
            "Peerless S-217-D Zobel 20 kHz rel 1 kHz must be -0.333 ±0.10 dB, got {db_20k_rel:+.3} dB"
        );

        let db_20 = measure_full_chain_db(20.0, 48_000.0, Oversampling::X2, &flat);
        assert!(
            (db_20 - db_1k).abs() <= 0.15,
            "20 Hz ({db_20:+.3} dB) must be within ±0.15 dB of 1 kHz ({db_1k:+.3} dB)"
        );

        let db_10k_rel =
            measure_full_chain_db(10_000.0, 48_000.0, Oversampling::X2, &flat) - db_1k;
        assert!(
            db_10k_rel.abs() <= 0.15,
            "10 kHz rel 1 kHz must be within ±0.15 dB, got {db_10k_rel:+.3} dB"
        );
    }

    #[test]
    fn uadx_isolated_hb_taper_test() {
        let flat_1k = measure_full_chain_db(
            1_000.0,
            48_000.0,
            Oversampling::X2,
            &PassiveEqSettings::default(),
        );

        for (hb, target) in [
            (2.0_f32, 1.67_f64),
            (4.0, 3.82),
            (6.0, 6.67),
            (8.0, 10.97),
            (10.0, 19.80),
        ] {
            let s = PassiveEqSettings {
                high_freq_hz: 8_000.0,
                high_boost: hb,
                bandwidth: 0.0,
                ..Default::default()
            };
            let db = measure_full_chain_db(8_000.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            assert!(
                (db - target).abs() <= 0.35,
                "HB={hb} Sharp @ 8 kHz rel flat must be {target:+.2} ±0.35 dB, got {db:+.3} dB"
            );
        }
    }

    #[test]
    fn uadx_isolated_bw_taper_test() {
        let flat_1k = measure_full_chain_db(
            1_000.0,
            48_000.0,
            Oversampling::X2,
            &PassiveEqSettings::default(),
        );

        for (bw, tgt_8k, tgt_2k) in [
            (0.0_f32, 19.80_f64, 3.30_f64),
            (3.0, 15.17, 3.58),
            (7.0, 12.28, 3.81),
            (10.0, 10.82, 3.93),
        ] {
            let s = PassiveEqSettings {
                high_freq_hz: 8_000.0,
                high_boost: 10.0,
                bandwidth: bw,
                ..Default::default()
            };
            let db_8k = measure_full_chain_db(8_000.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            let db_2k = measure_full_chain_db(2_000.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            assert!(
                (db_8k - tgt_8k).abs() <= 0.35,
                "BW={bw} @ 8 kHz rel flat must be {tgt_8k:+.2} ±0.35 dB, got {db_8k:+.3} dB"
            );
            assert!(
                (db_2k - tgt_2k).abs() <= 0.35,
                "BW={bw} @ 2 kHz rel flat must be {tgt_2k:+.2} ±0.35 dB, got {db_2k:+.3} dB"
            );
        }
    }

    #[test]
    fn uadx_isolated_all_7_kcs_taps_test() {
        let flat_1k = measure_full_chain_db(
            1_000.0,
            48_000.0,
            Oversampling::X2,
            &PassiveEqSettings::default(),
        );

        for (kcs_hz, skirt_hz, tgt_peak, tgt_skirt) in [
            (3_000.0, 1_000.0, 10.86, 5.39),
            (4_000.0, 1_200.0, 10.85, 4.87),
            (5_000.0, 1_500.0, 10.85, 4.06),
            (8_000.0, 2_500.0, 10.82, 5.16),
            (10_000.0, 3_000.0, 10.79, 6.00),
            (12_000.0, 3_500.0, 10.75, 4.77),
            (16_000.0, 5_000.0, 10.60, 1.99),
        ] {
            let s = PassiveEqSettings {
                high_freq_hz: kcs_hz,
                high_boost: 10.0,
                bandwidth: 10.0,
                ..Default::default()
            };
            let db_peak = measure_full_chain_db(kcs_hz, 48_000.0, Oversampling::X2, &s) - flat_1k;
            let db_skirt =
                measure_full_chain_db(skirt_hz, 48_000.0, Oversampling::X2, &s) - flat_1k;
            assert!(
                (db_peak - tgt_peak).abs() <= 0.35,
                "KCS={kcs_hz} Hz Broad peak rel flat must be {tgt_peak:+.2} ±0.35 dB, got {db_peak:+.3} dB"
            );
            assert!(
                (db_skirt - tgt_skirt).abs() <= 0.35,
                "KCS={kcs_hz} Hz Broad skirt@{skirt_hz} Hz rel flat must be {tgt_skirt:+.2} ±0.35 dB, got {db_skirt:+.3} dB"
            );
        }
    }

    #[test]
    fn uadx_isolated_high_atten_test() {
        let flat_1k = measure_full_chain_db(
            1_000.0,
            48_000.0,
            Oversampling::X2,
            &PassiveEqSettings::default(),
        );

        for (sel_hz, f_mid, tgt_mid, tgt_20k) in [
            (5_000.0, 5_000.0, -16.36, -20.47),
            (10_000.0, 8_000.0, -15.11, -19.43),
            (20_000.0, 10_000.0, -12.21, -16.93),
        ] {
            let s = PassiveEqSettings {
                high_atten: 10.0,
                high_atten_freq_hz: sel_hz,
                ..Default::default()
            };
            let db_mid = measure_full_chain_db(f_mid, 48_000.0, Oversampling::X2, &s) - flat_1k;
            let db_20k =
                measure_full_chain_db(20_000.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            assert!(
                (db_mid - tgt_mid).abs() <= 0.35,
                "HA=10 @ {sel_hz} Hz ({f_mid} Hz) rel flat must be {tgt_mid:+.2} ±0.35 dB, got {db_mid:+.3} dB"
            );
            assert!(
                (db_20k - tgt_20k).abs() <= 0.35,
                "HA=10 @ {sel_hz} Hz (20 kHz) rel flat must be {tgt_20k:+.2} ±0.35 dB, got {db_20k:+.3} dB"
            );
        }

        for (ha, tgt_20k) in [(3.0_f32, -2.16_f64), (5.0, -4.57), (7.0, -7.37)] {
            let s = PassiveEqSettings {
                high_atten: ha,
                high_atten_freq_hz: 10_000.0,
                ..Default::default()
            };
            let db_20k =
                measure_full_chain_db(20_000.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            assert!(
                (db_20k - tgt_20k).abs() <= 0.35,
                "HA={ha} @ 10k (20 kHz) rel flat must be {tgt_20k:+.2} ±0.35 dB, got {db_20k:+.3} dB"
            );
        }
    }

    #[test]
    fn uadx_isolated_low_end_test() {
        let flat_1k = measure_full_chain_db(
            1_000.0,
            48_000.0,
            Oversampling::X2,
            &PassiveEqSettings::default(),
        );

        for (lb, tgt_20, tgt_100) in [
            (3.0_f32, 1.76_f64, 1.77_f64),
            (5.0, 7.78, 7.13),
            (7.0, 13.55, 10.07),
            (10.0, 16.02, 10.56),
        ] {
            let s = PassiveEqSettings {
                low_freq_hz: 60.0,
                low_boost: lb,
                ..Default::default()
            };
            let db_20 = measure_full_chain_db(20.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            let db_100 = measure_full_chain_db(100.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            assert!(
                (db_20 - tgt_20).abs() <= 0.35,
                "LB={lb} @ 20 Hz rel flat must be {tgt_20:+.2} ±0.35 dB, got {db_20:+.3} dB"
            );
            assert!(
                (db_100 - tgt_100).abs() <= 0.35,
                "LB={lb} @ 100 Hz rel flat must be {tgt_100:+.2} ±0.35 dB, got {db_100:+.3} dB"
            );
        }

        for (la, tgt_20, tgt_100) in [
            (3.0_f32, -2.41_f64, -2.40_f64),
            (5.0, -8.64, -8.43),
            (7.0, -15.62, -13.97),
            (10.0, -20.01, -16.04),
        ] {
            let s = PassiveEqSettings {
                low_freq_hz: 60.0,
                low_atten: la,
                ..Default::default()
            };
            let db_20 = measure_full_chain_db(20.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            let db_100 = measure_full_chain_db(100.0, 48_000.0, Oversampling::X2, &s) - flat_1k;
            assert!(
                (db_20 - tgt_20).abs() <= 0.35,
                "LA={la} @ 20 Hz rel flat must be {tgt_20:+.2} ±0.35 dB, got {db_20:+.3} dB"
            );
            assert!(
                (db_100 - tgt_100).abs() <= 0.35,
                "LA={la} @ 100 Hz rel flat must be {tgt_100:+.2} ±0.35 dB, got {db_100:+.3} dB"
            );
        }
    }

    #[test]
    fn uadx_cross_interaction_sanity_test() {
        type CrossInteractionScene<'a> = (&'a str, PassiveEqSettings, f64, &'a [(f64, f64)]);
        let scenes: [CrossInteractionScene<'_>; 5] = [
            (
                "Broad 10k Dome",
                PassiveEqSettings {
                    low_freq_hz: 60.0,
                    low_boost: 4.1,
                    low_atten: 3.3,
                    high_freq_hz: 10_000.0,
                    high_boost: 6.4,
                    bandwidth: 10.0,
                    high_atten: 0.0,
                    high_atten_freq_hz: 10_000.0,
                },
                0.25,
                &[
                    (100.0, 3.99),
                    (1_000.0, 0.46),
                    (2_000.0, 1.34),
                    (3_000.0, 2.78),
                    (5_000.0, 4.54),
                    (10_000.0, 5.57),
                    (12_000.0, 5.51),
                    (20_000.0, 4.59),
                ],
            ),
            (
                "Mod 4/4/5/8/5",
                PassiveEqSettings {
                    low_freq_hz: 60.0,
                    low_boost: 4.0,
                    low_atten: 4.0,
                    high_freq_hz: 8_000.0,
                    high_boost: 5.0,
                    bandwidth: 8.0,
                    high_atten: 5.0,
                    high_atten_freq_hz: 10_000.0,
                },
                1.25,
                &[
                    (20.0, 2.78),
                    (100.0, 2.67),
                    (1_800.0, -1.32),
                    (8_000.0, 0.45),
                    (20_000.0, -1.56),
                ],
            ),
            (
                "Mix 3/3/7/7/5@20k",
                PassiveEqSettings {
                    low_freq_hz: 60.0,
                    low_boost: 3.0,
                    low_atten: 3.0,
                    high_freq_hz: 8_000.0,
                    high_boost: 7.0,
                    bandwidth: 7.0,
                    high_atten: 5.0,
                    high_atten_freq_hz: 20_000.0,
                },
                1.25,
                &[
                    (20.0, 1.02),
                    (100.0, 1.03),
                    (1_000.0, 0.90),
                    (3_000.0, 2.02),
                    (8_000.0, 3.76),
                    (20_000.0, 0.23),
                ],
            ),
            (
                "MaxA 10k/20k",
                PassiveEqSettings {
                    low_freq_hz: 60.0,
                    low_boost: 10.0,
                    low_atten: 10.0,
                    high_freq_hz: 10_000.0,
                    high_boost: 10.0,
                    bandwidth: 10.0,
                    high_atten: 10.0,
                    high_atten_freq_hz: 20_000.0,
                },
                1.00,
                &[
                    (80.0, 11.58),
                    (200.0, 4.27),
                    (550.0, -3.00),
                    (7_000.0, 4.20),
                    (20_000.0, -5.15),
                ],
            ),
            (
                "MaxB 8k/10k",
                PassiveEqSettings {
                    low_freq_hz: 60.0,
                    low_boost: 10.0,
                    low_atten: 10.0,
                    high_freq_hz: 8_000.0,
                    high_boost: 10.0,
                    bandwidth: 10.0,
                    high_atten: 10.0,
                    high_atten_freq_hz: 10_000.0,
                },
                0.60,
                &[
                    (80.0, 11.59),
                    (100.0, 10.10),
                    (200.0, 4.51),
                    (620.0, -2.07),
                    (6_200.0, 1.51),
                    (20_000.0, -10.69),
                ],
            ),
        ];

        for (name, settings, tol, points) in scenes {
            println!("=== Cross-Interaction: {name} ===");
            for &(freq, uadx_db) in points {
                let sim_db = measure_full_chain_db(freq, 48_000.0, Oversampling::X2, &settings);
                let diff = sim_db - uadx_db;
                println!("  {freq:>5.0} Hz: Sim={sim_db:+6.2} dB  UADx={uadx_db:+6.2} dB  diff={diff:+5.2} dB");
                assert!(
                    diff.abs() <= tol,
                    "{name} @ {freq} Hz: Sim={sim_db:+.2} vs UADx={uadx_db:+.2} (diff {diff:+.2} exceeds ±{tol:.2} dB)"
                );
            }
        }
    }

    #[test]
    fn os_1x_2x_4x_frequency_response_consistent() {
        let uadx_ref = PassiveEqSettings {
            low_freq_hz: 100.0,
            low_boost: 4.0,
            low_atten: 4.0,
            high_freq_hz: 8_000.0,
            high_boost: 4.0,
            bandwidth: 8.0,
            high_atten: 4.0,
            high_atten_freq_hz: 10_000.0,
        };

        for &f in &[20.0, 100.0, 1_000.0, 2_000.0, 8_000.0, 16_000.0, 20_000.0] {
            let db1 = measure_full_chain_db(f, 48_000.0, Oversampling::X1, &uadx_ref);
            let db2 = measure_full_chain_db(f, 48_000.0, Oversampling::X2, &uadx_ref);
            let db4 = measure_full_chain_db(f, 48_000.0, Oversampling::X4, &uadx_ref);
            let tol_2x4x = if f >= 20_000.0 { 0.20 } else { 0.15 };
            assert!(
                (db1 - db2).abs() <= 0.15,
                "1x vs 2x mismatch at {f} Hz: {db1:+.3} vs {db2:+.3}"
            );
            assert!(
                (db2 - db4).abs() <= tol_2x4x,
                "2x vs 4x mismatch at {f} Hz: {db2:+.3} vs {db4:+.3}"
            );
            assert!(
                (db1 - db4).abs() <= tol_2x4x,
                "1x vs 4x mismatch at {f} Hz: {db1:+.3} vs {db4:+.3}"
            );
        }
    }
}

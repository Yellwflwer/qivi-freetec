//! Analog amplifier and transformer stage for the QIVI FreeTec EQP-1A (`DWG. E-72,658-2`):
//! Triad HS-56 Input Transformer -> [Passive EQ] -> Triad HS-29 Interstage Transformer ->
//! 12AX7/12AU7 Push-Pull Tube Makeup Amp -> Peerless S-217-D Output Transformer ->
//! Subsonic/DC Blocker -> Output Trim.

use crate::dsp::calibration::{
    MAKEUP_GAIN_OFFSET_DB, PASSIVE_INSERTION_LOSS_DB, PEERLESS_ZOBEL_DEPTH, PEERLESS_ZOBEL_HZ,
    SUBSONIC_HP_HZ, TRANSFORMER_SAT, TUBE_DRIVE,
};
use std::f64::consts::PI;

/// Sanitizes non-finite and subnormal (`< 1e-25`) values safely back to `0.0`.
#[inline(always)]
fn sanitize_f64(v: f64) -> f64 {
    let a = v.abs();
    if (1e-25..f64::INFINITY).contains(&a) {
        v
    } else {
        0.0
    }
}

/// Flat-top strictly monotonic algebraic soft-ceiling saturator (`x - O(x^5)`)
/// using pre-inverted `inv_ceiling` and a single hardware `sqrt`, preserving linearity
/// through `0 dBFS` with zero foldback and zero division.
#[inline(always)]
fn soft_ceiling_inv(x: f64, inv_ceiling: f64) -> f64 {
    let u = x * inv_ceiling;
    let u2 = u * u;
    let u4 = u2 * u2;
    x * ((1.0 + u2) / (1.0 + u2 + u4)).sqrt()
}

/// Frequency-dependent magnetic transformer stage with cached sample-rate coefficients.
#[derive(Debug, Clone)]
struct TransformerStage {
    lf_flux_s: f64,
    core_hp_s: f64,
    cached_fs: f64,
    g_flux: f64,
    inv_1_plus_g_flux: f64,
    g_core_hp: f64,
    inv_1_plus_g_core_hp: f64,
    inv_ceiling: f64,
    k_odd3: f64,
    k_odd5: f64,
    k_asym2: f64,
}

impl TransformerStage {
    fn new(sat_amount: f64) -> Self {
        let drive = sat_amount * TRANSFORMER_SAT;
        Self {
            lf_flux_s: 0.0,
            core_hp_s: 0.0,
            cached_fs: -1.0,
            g_flux: 0.0,
            inv_1_plus_g_flux: 1.0,
            g_core_hp: 0.0,
            inv_1_plus_g_core_hp: 1.0,
            inv_ceiling: drive.max(0.25) / 12.5,
            k_odd3: -0.015 * drive,
            k_odd5: -0.18 * drive,
            k_asym2: -0.008 * drive,
        }
    }

    fn reset(&mut self) {
        self.lf_flux_s = 0.0;
        self.core_hp_s = 0.0;
    }

    #[inline]
    fn update_coeffs(&mut self, fs: f64) {
        let nyquist = 0.45 * fs;
        self.g_flux = (PI * 28.0_f64.min(nyquist) / fs).tan();
        self.inv_1_plus_g_flux = 1.0 / (1.0 + self.g_flux);
        self.g_core_hp = (PI * 55.0_f64.min(nyquist) / fs).tan();
        self.inv_1_plus_g_core_hp = 1.0 / (1.0 + self.g_core_hp);
        self.cached_fs = fs;
    }

    #[inline(always)]
    fn ensure_rate(&mut self, fs: f64) {
        if fs != self.cached_fs {
            self.update_coeffs(fs);
        }
    }

    #[inline(always)]
    fn process_cached(&mut self, x: f64) -> f64 {
        let x = sanitize_f64(x);

        // Low-frequency magnetic core flux proxy (~28 Hz LP, B ∝ V/f -> drops -67 dB on v^3 by 450 Hz).
        let v_flux = (self.g_flux * x + self.lf_flux_s) * self.inv_1_plus_g_flux;
        self.lf_flux_s = sanitize_f64(2.0 * v_flux - self.lf_flux_s);

        // Branchless flux-density clamp (transparent through +13 dBFS, monotonic through +24 dBFS).
        let v_c = v_flux.clamp(-2.2, 2.2);
        let v_c2 = v_c * v_c;
        let v_c3 = v_c2 * v_c;
        let v_c5 = v_c3 * v_c2;

        // Band-limited Faraday derivative (dPhi_nl/dt via 55 Hz TPT HPF) on odd core hysteresis
        // keeps 20 Hz as the true Hammerstein peak while transitioning smoothly to the tube floor by ~450 Hz.
        let odd_hyst = self.k_odd3 * v_c3 + self.k_odd5 * v_c5;
        let v_hp_lp = (self.g_core_hp * odd_hyst + self.core_hp_s) * self.inv_1_plus_g_core_hp;
        self.core_hp_s = sanitize_f64(2.0 * v_hp_lp - self.core_hp_s);
        let hp_odd = odd_hyst - v_hp_lp;

        let asym = self.k_asym2 * v_c2;
        let lf_sat = x + asym + hp_odd;
        let y_sat = if lf_sat.abs() > 2.5 {
            soft_ceiling_inv(lf_sat, self.inv_ceiling)
        } else {
            lf_sat
        };

        sanitize_f64(y_sat)
    }

    #[inline(always)]
    fn process(&mut self, x: f64, fs: f64) -> f64 {
        self.ensure_rate(fs);
        self.process_cached(x)
    }
}

/// 12AX7 + 12AU7 Push-Pull Tube Makeup Amplifier (with Peerless S-217-D feedback loop),
/// cached envelope coefficients, and monotonic soft-bounded triode waveshaping.
#[derive(Debug, Clone)]
struct TubeMakeupStage {
    cathode_env: f64,
    cached_fs: f64,
    attack_coeff: f64,
    release_coeff: f64,
}

impl TubeMakeupStage {
    fn new() -> Self {
        Self {
            cathode_env: 0.0,
            cached_fs: -1.0,
            attack_coeff: 0.0,
            release_coeff: 0.0,
        }
    }

    fn reset(&mut self) {
        self.cathode_env = 0.0;
    }

    #[inline]
    fn update_coeffs(&mut self, fs: f64) {
        self.attack_coeff = (-1.0 / (0.005 * fs)).exp();
        self.release_coeff = (-1.0 / (0.120 * fs)).exp();
        self.cached_fs = fs;
    }

    #[inline(always)]
    fn ensure_rate(&mut self, fs: f64) {
        if fs != self.cached_fs {
            self.update_coeffs(fs);
        }
    }

    #[inline(always)]
    fn process_cached(&mut self, x: f64) -> f64 {
        let x = sanitize_f64(x);

        let abs_x = x.abs();
        let coeff = if abs_x > self.cathode_env {
            self.attack_coeff
        } else {
            self.release_coeff
        };
        self.cathode_env = sanitize_f64(coeff * self.cathode_env + (1.0 - coeff) * abs_x);

        let bias = 0.000130 * TUBE_DRIVE * (1.0 + 0.6 * self.cathode_env.min(1.5));
        let odd = 0.00084 * TUBE_DRIVE;

        // Branchless clamp for monotonic triode curve with zero foldback distortion.
        let x_c = x.clamp(-4.5, 4.5);
        let y_raw = x + bias * x_c * x_c - odd * x_c * x_c * x_c;
        sanitize_f64(soft_ceiling_inv(y_raw, 1.0 / 10.8))
    }

    #[inline(always)]
    fn process(&mut self, x: f64, fs: f64) -> f64 {
        self.ensure_rate(fs);
        self.process_cached(x)
    }
}

/// Single-channel complete analog stage (Triad HS-56 input + post-EQ Triad HS-29 / 12AX7-12AU7 / Peerless S-217-D).
#[derive(Debug, Clone)]
pub struct AnalogStageChannel {
    sample_rate: f64,
    input_xfmr: TransformerStage,
    interstage_xfmr: TransformerStage,
    tube_amp: TubeMakeupStage,
    output_xfmr: TransformerStage,
    dc_blocker_s: f64,
    zobel_s: f64,
    // Precomputed constants for zero per-sample transcendentals/divisions in steady state:
    remaining_gain: f64,
    g_dc: f64,
    inv_1_plus_g_dc: f64,
    g_zobel: f64,
    inv_1_plus_g_zobel: f64,
    cached_trim_db: f64,
    cached_trim_lin: f64,
}

impl AnalogStageChannel {
    pub fn new(sample_rate: f64) -> Self {
        let sr = sample_rate.max(8_000.0);
        let remaining_makeup_db =
            PASSIVE_INSERTION_LOSS_DB + MAKEUP_GAIN_OFFSET_DB - 6.020599913279624;
        let g_dc = (PI * SUBSONIC_HP_HZ.min(0.45 * sr) / sr).tan();
        let g_zobel = (PI * PEERLESS_ZOBEL_HZ.min(0.45 * sr) / sr).tan();
        Self {
            sample_rate: sr,
            input_xfmr: TransformerStage::new(0.85),
            interstage_xfmr: TransformerStage::new(0.65),
            tube_amp: TubeMakeupStage::new(),
            output_xfmr: TransformerStage::new(1.0),
            dc_blocker_s: 0.0,
            zobel_s: 0.0,
            remaining_gain: 10.0_f64.powf(remaining_makeup_db / 20.0),
            g_dc,
            inv_1_plus_g_dc: 1.0 / (1.0 + g_dc),
            g_zobel,
            inv_1_plus_g_zobel: 1.0 / (1.0 + g_zobel),
            cached_trim_db: 0.0,
            cached_trim_lin: 1.0,
        }
    }

    pub fn set_sample_rate(&mut self, sample_rate: f64) {
        let sr = sample_rate.max(8_000.0);
        self.sample_rate = sr;
        self.g_dc = (PI * SUBSONIC_HP_HZ.min(0.45 * sr) / sr).tan();
        self.inv_1_plus_g_dc = 1.0 / (1.0 + self.g_dc);
        self.g_zobel = (PI * PEERLESS_ZOBEL_HZ.min(0.45 * sr) / sr).tan();
        self.inv_1_plus_g_zobel = 1.0 / (1.0 + self.g_zobel);
        self.reset();
    }

    pub fn reset(&mut self) {
        self.input_xfmr.reset();
        self.interstage_xfmr.reset();
        self.tube_amp.reset();
        self.output_xfmr.reset();
        self.dc_blocker_s = 0.0;
        self.zobel_s = 0.0;
    }

    /// Precomputes sample-rate and output-trim coefficients once per steady-state block.
    #[inline(always)]
    pub fn prepare_steady(&mut self, fs_os: f64, output_trim_db: f64) {
        self.input_xfmr.ensure_rate(fs_os);
        self.interstage_xfmr.ensure_rate(fs_os);
        self.tube_amp.ensure_rate(fs_os);
        self.output_xfmr.ensure_rate(fs_os);
        if output_trim_db != self.cached_trim_db {
            self.cached_trim_db = output_trim_db;
            self.cached_trim_lin = 10.0_f64.powf(output_trim_db / 20.0);
        }
    }

    #[inline(always)]
    pub fn process_input_cached(&mut self, x: f64) -> f64 {
        self.input_xfmr.process_cached(x)
    }

    #[inline(always)]
    pub fn process_post_eq_cached(&mut self, x_passive: f64) -> f64 {
        let v_interstage = self.interstage_xfmr.process_cached(x_passive * 2.0);
        let v_tube = self
            .tube_amp
            .process_cached(v_interstage * self.remaining_gain);
        self.output_xfmr.process_cached(v_tube)
    }

    #[inline(always)]
    pub fn process_dc_block_cached(&mut self, y_amp: f64) -> f64 {
        let y_amp = sanitize_f64(y_amp);
        let v_lp = (self.g_dc * y_amp + self.dc_blocker_s) * self.inv_1_plus_g_dc;
        self.dc_blocker_s = sanitize_f64(2.0 * v_lp - self.dc_blocker_s);
        let y_dc_blocked = y_amp - v_lp;

        let v_zobel_lp = (self.g_zobel * y_dc_blocked + self.zobel_s) * self.inv_1_plus_g_zobel;
        self.zobel_s = sanitize_f64(2.0 * v_zobel_lp - self.zobel_s);
        let y_zobel = y_dc_blocked - PEERLESS_ZOBEL_DEPTH * (y_dc_blocked - v_zobel_lp);

        sanitize_f64(y_zobel * self.cached_trim_lin)
    }

    /// Processes one Triad HS-56 input transformer sample at sample rate `fs`.
    #[inline(always)]
    pub fn process_input_at_rate(&mut self, x: f64, fs: f64) -> f64 {
        self.input_xfmr.process(x, fs)
    }

    /// Core post-EQ nonlinear chain at rate `fs`:
    /// Triad HS-29 1:2 Interstage Step-Up -> 12AX7/12AU7 Tube Makeup -> Peerless S-217-D Output Transformer.
    #[inline(always)]
    pub fn process_post_eq_at_rate(&mut self, x_passive: f64, fs: f64) -> f64 {
        let v_interstage = self.interstage_xfmr.process(x_passive * 2.0, fs);
        let v_tube = self
            .tube_amp
            .process(v_interstage * self.remaining_gain, fs);
        self.output_xfmr.process(v_tube, fs)
    }

    /// Applies the single 1st-order combined subsonic/DC blocker, Peerless S-217-D
    /// Zobel HF rounding (`~-0.50 dB @ 20 kHz`) at host rate, and clean output trim.
    #[inline(always)]
    pub fn process_dc_block_and_trim(&mut self, y_amp: f64, output_trim_db: f64) -> f64 {
        if output_trim_db != self.cached_trim_db {
            self.cached_trim_db = output_trim_db;
            self.cached_trim_lin = 10.0_f64.powf(output_trim_db / 20.0);
        }
        self.process_dc_block_cached(y_amp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::oversampling::Oversampler2x;
    use crate::params::Oversampling;

    #[derive(Debug, Clone, Copy)]
    struct HarmonicReport {
        gain_db: f64,
        thd_percent: f64,
        thd_db: f64,
        h2_dbc: f64,
        h3_dbc: f64,
        h4_dbc: f64,
        h5_dbc: f64,
    }

    /// Measures fundamental gain, THD (%), THD (dB), and H2..H5 levels (dBc) of a sine wave using Goertzel DFT.
    fn measure_harmonics(f0: f64, amp: f64, os: Oversampling) -> HarmonicReport {
        let fs = 48_000.0;
        let mut stage = AnalogStageChannel::new(fs);
        let mut os2 = Oversampler2x::<24>::new();
        let mut os4 = Oversampler2x::<12>::new();
        let mut os4_align_z1 = 0.0_f64;
        let pad = 10.0_f64.powf(-PASSIVE_INSERTION_LOSS_DB / 20.0);

        let settle = 24_000usize;
        let n_fft = 24_000usize;

        let mut re = [0.0_f64; 6];
        let mut im = [0.0_f64; 6];

        for n in 0..(settle + n_fft) {
            let x = amp * (2.0 * PI * f0 * n as f64 / fs).sin();
            let run_rate = |st: &mut AnalogStageChannel, s: f64, fs_os: f64| {
                let v = st.process_input_at_rate(s, fs_os);
                st.process_post_eq_at_rate(v * pad, fs_os)
            };
            let y_amp = match os {
                Oversampling::X1 => run_rate(&mut stage, x, fs),
                Oversampling::X2 => {
                    let fs2 = fs * 2.0;
                    let [u0, u1] = os2.upsample(x);
                    let y0 = run_rate(&mut stage, u0, fs2);
                    let y1 = run_rate(&mut stage, u1, fs2);
                    os2.downsample(y0, y1)
                }
                Oversampling::X4 => {
                    let fs4 = fs * 4.0;
                    let [u0, u1] = os2.upsample(x);
                    let [u00, u01] = os4.upsample(u0);
                    let o00 = run_rate(&mut stage, u00, fs4);
                    let o01 = run_rate(&mut stage, u01, fs4);
                    let z0 = os4.downsample(o00, o01);

                    let [u10, u11] = os4.upsample(u1);
                    let o10 = run_rate(&mut stage, u10, fs4);
                    let o11 = run_rate(&mut stage, u11, fs4);
                    let z1 = os4.downsample(o10, o11);

                    let d0 = os4_align_z1;
                    let d1 = z0;
                    os4_align_z1 = z1;
                    os2.downsample(d0, d1)
                }
            };
            let y = stage.process_dc_block_and_trim(y_amp, 0.0);
            assert!(y.is_finite(), "Non-finite output at sample {n}: {y}");

            if n >= settle {
                let k_idx = n - settle;
                for h in 1..=5 {
                    let angle = 2.0 * PI * (f0 * h as f64) * k_idx as f64 / fs;
                    re[h] += y * angle.cos();
                    im[h] += y * angle.sin();
                }
            }
        }

        let mag = |h: usize| -> f64 { 2.0 * (re[h].hypot(im[h])) / n_fft as f64 };
        let h1 = mag(1);
        let harmonics_rms = (2..=5).map(|h| mag(h).powi(2)).sum::<f64>().sqrt();
        let to_dbc = |h: usize| -> f64 { 20.0 * (mag(h) / h1).max(1e-12).log10() };
        HarmonicReport {
            gain_db: 20.0 * (h1 / amp).log10(),
            thd_percent: 100.0 * harmonics_rms / h1,
            thd_db: 20.0 * (harmonics_rms / h1).max(1e-12).log10(),
            h2_dbc: to_dbc(2),
            h3_dbc: to_dbc(3),
            h4_dbc: to_dbc(4),
            h5_dbc: to_dbc(5),
        }
    }

    #[test]
    fn unity_plus_1_1_db_gain_at_nominal_level() {
        let r = measure_harmonics(1_000.0, 1.0, Oversampling::X2);
        assert!(
            (r.gain_db - MAKEUP_GAIN_OFFSET_DB).abs() < 0.15,
            "Expected ~+{MAKEUP_GAIN_OFFSET_DB} dB unity-plus gain, got {r_gain:.3} dB",
            r_gain = r.gain_db
        );
        assert!(
            (-71.2..=-68.5).contains(&r.thd_db),
            "Expected THD in -71.2..=-68.5 dB at 1 kHz 0.00 dBFS, got {thd_db:.2} dB ({thd_pct:.4}%)",
            thd_db = r.thd_db,
            thd_pct = r.thd_percent
        );
        assert!(
            (0.027..=0.038).contains(&r.thd_percent),
            "Expected THD% in 0.027%..0.038% at 1 kHz 0.00 dBFS, got {:.4}%",
            r.thd_percent
        );
        assert!(
            (-71.0..=-68.0).contains(&r.h3_dbc),
            "Expected H3 in -71.0..=-68.0 dB at 1 kHz 0.00 dBFS, got {:.2} dB",
            r.h3_dbc
        );
        assert!(
            (-79.5..=-75.5).contains(&r.h2_dbc),
            "Expected H2 in -79.5..=-75.5 dB at 1 kHz 0.00 dBFS, got {:.2} dB",
            r.h2_dbc
        );
        assert!(
            r.h3_dbc > r.h2_dbc + 6.0,
            "Expected H3 ({:.2} dB) > H2 ({:.2} dB) + 6.0 dB",
            r.h3_dbc,
            r.h2_dbc
        );
        assert!(
            r.h5_dbc < -98.0,
            "Expected H5 < -98.0 dB at 1 kHz 0.00 dBFS, got {:.2} dB",
            r.h5_dbc
        );
        assert!(
            r.h4_dbc < -120.0,
            "Expected H4 < -120.0 dB at 1 kHz 0.00 dBFS, got {:.2} dB",
            r.h4_dbc
        );
    }

    #[test]
    fn low_frequency_transformer_core_saturation_test() {
        let r_1k = measure_harmonics(1_000.0, 1.0, Oversampling::X2);
        assert!(
            (-71.2..=-68.5).contains(&r_1k.thd_db),
            "1 kHz THD drifted: {:.2} dB",
            r_1k.thd_db
        );
        assert!(
            (-71.0..=-68.0).contains(&r_1k.h3_dbc),
            "1 kHz H3 drifted: {:.2} dB",
            r_1k.h3_dbc
        );
        assert!(
            (-79.5..=-75.5).contains(&r_1k.h2_dbc),
            "1 kHz H2 drifted: {:.2} dB",
            r_1k.h2_dbc
        );
        assert!(r_1k.h5_dbc < -98.0, "1 kHz H5 drifted: {:.2} dB", r_1k.h5_dbc);

        let r_20 = measure_harmonics(20.0, 1.0, Oversampling::X2);
        assert!(
            (-33.0..=-27.0).contains(&r_20.h3_dbc),
            "Expected 20 Hz H3 in -33.0..=-27.0 dB, got {:.2} dB",
            r_20.h3_dbc
        );
        assert!(
            (-45.0..=-38.0).contains(&r_20.h5_dbc),
            "Expected 20 Hz H5 in -45.0..=-38.0 dB, got {:.2} dB",
            r_20.h5_dbc
        );
        assert!(
            (-49.0..=-42.0).contains(&r_20.h2_dbc),
            "Expected 20 Hz H2 in -49.0..=-42.0 dB, got {:.2} dB",
            r_20.h2_dbc
        );

        let r_30 = measure_harmonics(30.0, 1.0, Oversampling::X2);
        assert!(
            (0.80..=1.25).contains(&r_30.gain_db),
            "Expected 30 Hz gain in +0.80..=+1.25 dB, got {:+.3} dB",
            r_30.gain_db
        );
        assert!(
            (-36.0..=-28.0).contains(&r_30.h3_dbc),
            "Expected 30 Hz H3 in -36.0..=-28.0 dB, got {:.2} dB",
            r_30.h3_dbc
        );

        let r_100 = measure_harmonics(100.0, 1.0, Oversampling::X2);
        assert!(
            r_20.h3_dbc > r_100.h3_dbc + 12.0,
            "Expected Hammerstein peak at 20 Hz without 130 Hz hump: 20 Hz H3={:.2} dB vs 100 Hz H3={:.2} dB",
            r_20.h3_dbc,
            r_100.h3_dbc
        );

        let r_450 = measure_harmonics(450.0, 1.0, Oversampling::X2);
        assert!(
            (r_450.h3_dbc - r_1k.h3_dbc).abs() <= 3.5,
            "Expected LF core to roll off by 450 Hz: 450 Hz H3={:.2} dB vs 1 kHz H3={:.2} dB",
            r_450.h3_dbc,
            r_1k.h3_dbc
        );
        assert!(
            r_450.h5_dbc < -90.0,
            "Expected 450 Hz H5 < -90.0 dB, got {:.2} dB",
            r_450.h5_dbc
        );
    }

    #[test]
    fn hot_signal_plus_20_dbfs_saturates_musically_without_clipping() {
        let amp = 10.0_f64.powf(20.0 / 20.0);
        let r = measure_harmonics(1_000.0, amp, Oversampling::X4);
        assert!(
            r.thd_percent > 1.0 && r.thd_percent < 25.0,
            "Expected musical saturation THD at +20 dBFS, got {:.2}%",
            r.thd_percent
        );
    }

    #[test]
    fn no_foldback_distortion_at_plus_24_dbfs() {
        let amp = 10.0_f64.powf(24.0 / 20.0); // ~15.85 linear peak
        let mut xfmr = TransformerStage::new(1.0);
        let mut tube = TubeMakeupStage::new();
        let fs = 96_000.0;
        let mut prev_tube = f64::NEG_INFINITY;
        for step in 0..=40 {
            let x = (step as f64 / 40.0) * amp;
            let y_x = xfmr.process(x, fs);
            let y_t = tube.process(x, fs);
            assert!(y_x.is_finite() && y_t.is_finite());
            assert!(
                y_t >= prev_tube - 1e-6,
                "Tube transfer folded back at x={x}: {prev_tube} -> {y_t}"
            );
            prev_tube = y_t;
        }
    }
}

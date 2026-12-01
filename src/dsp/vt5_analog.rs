//! Dedicated Class-A 6072A Single-Ended Triode & Jensen Transformer analog stage
//! for the **D.W. Fearn VT-5** mode (completely isolated from `analog_stage.rs`).
//!
//! Signal path:
//! `vt5_input_db` drive -> Jensen Input Transformer (LF core flux hysteresis) ->
//! `[VT-5 Passive LCR EQ]` -> Makeup Gain -> Class-A 6072A Triode (H2-dominant small-signal
//! curvature + soft Class-A clipping knee at `-6 dBFS`) -> Host-Rate DC Blocker +
//! Jensen Air Lift (`+0.55 dB @ 20 kHz`) & LF Transformer Contour -> `Output Trim`.

use crate::dsp::vt5_eq::VT5_PASSIVE_INSERTION_LOSS_DB;
use std::f64::consts::PI;

const VT5_DC_BLOCK_HZ: f64 = 1.2;
const VT5_AIR_SHELF_HZ: f64 = 1_550.0;
const VT5_AIR_SHELF_DEPTH: f64 = 0.0975;
/// Net unity-plus trim before Air Shelf (`+0.253 dB @ 1 kHz`) so Flat `1 kHz = +0.236 dB`.
const VT5_PRE_SHELF_OFFSET_DB: f64 = -0.017;

#[inline(always)]
fn sanitize_f64(v: f64) -> f64 {
    let a = v.abs();
    if (1e-25..f64::INFINITY).contains(&a) {
        v
    } else {
        0.0
    }
}

/// Flat-top strictly monotonic algebraic soft-ceiling saturator (`x - O(x^5)`).
#[inline(always)]
fn soft_ceiling_inv(x: f64, inv_ceiling: f64) -> f64 {
    let u = x * inv_ceiling;
    let u2 = u * u;
    let u4 = u2 * u2;
    x * ((1.0 + u2) / (1.0 + u2 + u4)).sqrt()
}

/// Direct-Form II Transposed biquad used for host-rate Jensen transformer LF contour.
#[derive(Debug, Clone, Copy, Default)]
struct BiquadPeak {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl BiquadPeak {
    fn set_peaking(&mut self, fs: f64, f0: f64, q: f64, gain_db: f64) {
        let w0 = 2.0 * PI * f0.min(0.45 * fs) / fs;
        let a = 10.0_f64.powf(gain_db / 40.0);
        let alpha = w0.sin() / (2.0 * q);
        let cos_w0 = w0.cos();

        let b0 = 1.0 + alpha * a;
        let b1 = -2.0 * cos_w0;
        let b2 = 1.0 - alpha * a;
        let a0 = 1.0 + alpha / a;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha / a;
        let inv_a0 = 1.0 / a0;

        self.b0 = b0 * inv_a0;
        self.b1 = b1 * inv_a0;
        self.b2 = b2 * inv_a0;
        self.a1 = a1 * inv_a0;
        self.a2 = a2 * inv_a0;
    }

    #[inline]
    fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }

    #[inline(always)]
    fn process(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = sanitize_f64(self.b1 * x - self.a1 * y + self.z2);
        self.z2 = sanitize_f64(self.b2 * x - self.a2 * y);
        sanitize_f64(y)
    }
}

/// Single-channel D.W. Fearn VT-5 analog stage (zero heap allocations).
#[derive(Debug, Clone)]
pub struct Vt5AnalogStage {
    sample_rate: f64,
    // Jensen input transformer LF flux hysteresis state & cached coeffs
    lf_flux_s: f64,
    cached_os_fs: f64,
    g_flux: f64,
    inv_1_plus_g_flux: f64,
    // Makeup gain restoring passive insertion loss
    makeup_lin: f64,
    // Host-rate DC blocker + Jensen air lift + subtle LF transformer contour
    dc_s: f64,
    g_dc: f64,
    inv_1_plus_g_dc: f64,
    air_s: f64,
    g_air: f64,
    inv_1_plus_g_air: f64,
    lf_dip: BiquadPeak,
    lf_sub: BiquadPeak,
    // Cached dB -> linear converters
    cached_in_db: f64,
    cached_in_lin: f64,
    cached_trim_db: f64,
    cached_trim_lin: f64,
}

impl Vt5AnalogStage {
    pub fn new(sample_rate: f64) -> Self {
        let mut stage = Self {
            sample_rate: sample_rate.max(8_000.0),
            lf_flux_s: 0.0,
            cached_os_fs: -1.0,
            g_flux: 0.0,
            inv_1_plus_g_flux: 1.0,
            makeup_lin: 10.0_f64.powf((VT5_PASSIVE_INSERTION_LOSS_DB + VT5_PRE_SHELF_OFFSET_DB) / 20.0),
            dc_s: 0.0,
            g_dc: 0.0,
            inv_1_plus_g_dc: 1.0,
            air_s: 0.0,
            g_air: 0.0,
            inv_1_plus_g_air: 1.0,
            lf_dip: BiquadPeak::default(),
            lf_sub: BiquadPeak::default(),
            cached_in_db: 0.0,
            cached_in_lin: 1.0,
            cached_trim_db: 0.0,
            cached_trim_lin: 1.0,
        };
        stage.set_sample_rate(sample_rate);
        stage
    }

    pub fn set_sample_rate(&mut self, sample_rate: f64) {
        let sr = sample_rate.max(8_000.0);
        self.sample_rate = sr;
        self.cached_os_fs = -1.0;

        self.g_dc = (PI * VT5_DC_BLOCK_HZ.min(0.45 * sr) / sr).tan();
        self.inv_1_plus_g_dc = 1.0 / (1.0 + self.g_dc);

        self.g_air = (PI * VT5_AIR_SHELF_HZ.min(0.45 * sr) / sr).tan();
        self.inv_1_plus_g_air = 1.0 / (1.0 + self.g_air);

        self.lf_dip.set_peaking(sr, 52.0, 0.70, -0.12);
        self.lf_sub.set_peaking(sr, 18.0, 1.00, 0.21);
        self.reset();
    }

    pub fn reset(&mut self) {
        self.lf_flux_s = 0.0;
        self.dc_s = 0.0;
        self.air_s = 0.0;
        self.lf_dip.reset();
        self.lf_sub.reset();
    }

    #[inline(always)]
    fn update_os_coeffs(&mut self, fs: f64) {
        self.g_flux = (PI * 160.0_f64.min(0.45 * fs) / fs).tan();
        self.inv_1_plus_g_flux = 1.0 / (1.0 + self.g_flux);
        self.cached_os_fs = fs;
    }

    /// Precomputes oversampled flux rate, input drive, and output trim once per steady-state block.
    #[inline(always)]
    pub fn prepare_steady(&mut self, fs: f64, input_db: f64, output_trim_db: f64) {
        if fs != self.cached_os_fs {
            self.update_os_coeffs(fs);
        }
        if input_db != self.cached_in_db {
            self.cached_in_db = input_db;
            self.cached_in_lin = 10.0_f64.powf(input_db / 20.0);
        }
        if output_trim_db != self.cached_trim_db {
            self.cached_trim_db = output_trim_db;
            self.cached_trim_lin = 10.0_f64.powf(output_trim_db / 20.0);
        }
    }

    #[inline(always)]
    pub fn process_input_cached(&mut self, x: f64) -> f64 {
        let driven = sanitize_f64(x) * self.cached_in_lin;

        // 1. Jensen input transformer LF magnetic core flux (~160 Hz LP):
        // clean at -18 dBFS, warm LF core hysteresis at -6 dBFS, strictly bounded on hot transients.
        let v_flux = (self.g_flux * driven + self.lf_flux_s) * self.inv_1_plus_g_flux;
        self.lf_flux_s = sanitize_f64(2.0 * v_flux - self.lf_flux_s);

        // Exact deadzone skip: |soft_ceiling_inv(v_flux, _)| <= |v_flux|, so |v_flux| <= 0.19 implies lf_nl == 0.
        let lf_nl = if v_flux.abs() > 0.19 {
            let v_c = soft_ceiling_inv(v_flux, 1.0 / 1.2);
            let af = v_c.abs();
            if af > 0.19 {
                let ex = af - 0.19;
                let ex_s = ex / (1.0 + 0.35 * ex);
                let ex2 = ex_s * ex_s;
                let sgn = if v_c >= 0.0 { 1.0 } else { -1.0 };
                -0.185 * ex2 - 0.78 * sgn * (ex2 * ex_s)
            } else {
                0.0
            }
        } else {
            0.0
        };

        let x_xfmr = driven + lf_nl;

        // 2. V1 Class-A 6072A input triode (H2-dominant small-signal warmth + soft Class-A knee
        // between -12 dBFS and -6 dBFS). Outer monotonic ceiling (`O(x^5)` flat-top) guarantees
        // strict monotonicity (`dy/du > 0.32`) and zero foldback even at +30 dBFS.
        let u = soft_ceiling_inv(x_xfmr, 1.0 / 2.5);
        let mut y = u + 0.0085 * u * u - 0.024 * u * u * u;
        if u > 0.275 {
            let d = u - 0.275;
            let d2 = d * d;
            y -= (1.08 * d2 * d) / (1.0 + 4.5 * d2);
        } else if u < -0.305 {
            let d = -u - 0.305;
            let d2 = d * d;
            y += (0.69 * d2 * d) / (1.0 + 4.5 * d2);
        }

        sanitize_f64(y)
    }

    /// Input drive (`vt5_input_db`), Jensen input transformer LF core flux hysteresis,
    /// and V1 Class-A 6072A single-ended input triode stage (before passive LCR EQ, matching
    /// real D.W. Fearn VT-5 hardware architecture).
    #[inline(always)]
    pub fn process_input_at_rate(&mut self, x: f64, fs: f64, input_db: f64) -> f64 {
        if input_db != self.cached_in_db {
            self.cached_in_db = input_db;
            self.cached_in_lin = 10.0_f64.powf(input_db / 20.0);
        }
        if fs != self.cached_os_fs {
            self.update_os_coeffs(fs);
        }
        self.process_input_cached(x)
    }

    /// Post-EQ high-headroom (+28 dBu) Class-A makeup amplifier restoring the passive LCR
    /// insertion loss with monotonic outer rail protection (does not crush +18 dB EQ boosts
    /// on nominal -18 dBFS signals).
    #[inline(always)]
    pub fn process_post_eq_at_rate(&mut self, x_passive: f64, _fs: f64) -> f64 {
        let x = sanitize_f64(x_passive) * self.makeup_lin;
        sanitize_f64(soft_ceiling_inv(x, 1.0 / 3.5))
    }

    #[inline(always)]
    pub fn process_dc_block_cached(&mut self, y_amp: f64) -> f64 {
        let y_amp = sanitize_f64(y_amp);

        // 1. Subsonic/DC blocker (1.2 Hz)
        let v_dc = (self.g_dc * y_amp + self.dc_s) * self.inv_1_plus_g_dc;
        self.dc_s = sanitize_f64(2.0 * v_dc - self.dc_s);
        let y_dc = y_amp - v_dc;

        // 2. Jensen Output Transformer Air Lift (+0.55 dB rel 1 kHz at 10..20 kHz)
        let v_air_lp = (self.g_air * y_dc + self.air_s) * self.inv_1_plus_g_air;
        self.air_s = sanitize_f64(2.0 * v_air_lp - self.air_s);
        let y_air = y_dc + VT5_AIR_SHELF_DEPTH * (y_dc - v_air_lp);

        // 3. Subtle Jensen LF transformer contour (20 Hz / 50 Hz / 100 Hz)
        let y_voiced = self.lf_sub.process(self.lf_dip.process(y_air));

        sanitize_f64(y_voiced * self.cached_trim_lin)
    }

    /// Host-rate DC blocker, Jensen Air Lift (`+0.55 dB @ 20 kHz`), LF transformer contour, and output trim.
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
    use crate::dsp::vt5_eq::Vt5EqSettings;
    use crate::dsp::Vt5ChannelDsp;
    use crate::params::Oversampling;

    struct Vt5HarmReport {
        gain_db: f64,
        thd_pct: f64,
        thd_db: f64,
        h2_dbc: f64,
        h3_dbc: f64,
        h4_dbc: f64,
        h5_dbc: f64,
    }

    fn measure_vt5_harmonics(f0: f64, level_dbfs: f64) -> Vt5HarmReport {
        let sr = 48_000.0;
        let mut dsp = Vt5ChannelDsp::new(sr);
        let flat = Vt5EqSettings::default();
        let amp = 10.0_f64.powf(level_dbfs / 20.0);
        let settle = 24_000usize;
        let n_fft = 24_000usize;

        let mut re = [0.0_f64; 6];
        let mut im = [0.0_f64; 6];
        for n in 0..(settle + n_fft) {
            let x = amp * (2.0 * PI * f0 * n as f64 / sr).sin();
            let y = dsp.process_simple(x, Oversampling::X2, true, &flat, 0.0, 0.0);
            assert!(y.is_finite());
            if n >= settle {
                let k = n - settle;
                for h in 1..=5 {
                    let ang = 2.0 * PI * (f0 * h as f64) * k as f64 / sr;
                    re[h] += y * ang.cos();
                    im[h] += y * ang.sin();
                }
            }
        }
        let mag = |h: usize| -> f64 { 2.0 * re[h].hypot(im[h]) / n_fft as f64 };
        let h1 = mag(1).max(1e-12);
        let hrms = (2..=5).map(|h| mag(h).powi(2)).sum::<f64>().sqrt();
        let dbc = |h: usize| -> f64 { 20.0 * (mag(h) / h1).max(1e-12).log10() };
        Vt5HarmReport {
            gain_db: 20.0 * (h1 / amp).log10(),
            thd_pct: 100.0 * hrms / h1,
            thd_db: 20.0 * (hrms / h1).max(1e-12).log10(),
            h2_dbc: dbc(2),
            h3_dbc: dbc(3),
            h4_dbc: dbc(4),
            h5_dbc: dbc(5),
        }
    }

    #[test]
    fn vt5_class_a_6072a_and_jensen_harmonics_test() {
        let r_1k_18 = measure_vt5_harmonics(1_000.0, -18.0);
        let r_1k_12 = measure_vt5_harmonics(1_000.0, -12.0);
        let r_1k_6 = measure_vt5_harmonics(1_000.0, -6.0);
        let r_100_18 = measure_vt5_harmonics(100.0, -18.0);
        let r_100_6 = measure_vt5_harmonics(100.0, -6.0);

        for (lbl, r) in [
            ("1kHz -18dBFS", &r_1k_18),
            ("1kHz -12dBFS", &r_1k_12),
            ("1kHz  -6dBFS", &r_1k_6),
            ("100Hz -18dBFS", &r_100_18),
            ("100Hz  -6dBFS", &r_100_6),
        ] {
            println!(
                "VT5_HARM {lbl}: gain={:+.3} dB | THD={:.4}% ({:+.2} dB) | H2={:+.2} H3={:+.2} H4={:+.2} H5={:+.2} dBc",
                r.gain_db, r.thd_pct, r.thd_db, r.h2_dbc, r.h3_dbc, r.h4_dbc, r.h5_dbc
            );
        }

        // 1 kHz, -18 dBFS: H2-dominant Class-A warmth (~0.054%, H2 ~ -65.5, H3 ~ -81.6, H4 < -88)
        assert!((0.040..=0.070).contains(&r_1k_18.thd_pct), "1k -18 THD%: {:.4}", r_1k_18.thd_pct);
        assert!((-68.0..=-63.0).contains(&r_1k_18.h2_dbc), "1k -18 H2: {:.2}", r_1k_18.h2_dbc);
        assert!((-84.0..=-78.0).contains(&r_1k_18.h3_dbc), "1k -18 H3: {:.2}", r_1k_18.h3_dbc);
        assert!(r_1k_18.h2_dbc > r_1k_18.h3_dbc + 10.0, "1k -18 must be H2-dominant");
        assert!(r_1k_18.h4_dbc < -88.0, "1k -18 H4: {:.2}", r_1k_18.h4_dbc);

        // 1 kHz, -12 dBFS: THD ~ 0.103%, H2 ~ -60.3, H3 ~ -68.5
        assert!((0.080..=0.135).contains(&r_1k_12.thd_pct), "1k -12 THD%: {:.4}", r_1k_12.thd_pct);
        assert!((-62.5..=-57.5).contains(&r_1k_12.h2_dbc), "1k -12 H2: {:.2}", r_1k_12.h2_dbc);
        assert!((-72.0..=-65.0).contains(&r_1k_12.h3_dbc), "1k -12 H3: {:.2}", r_1k_12.h3_dbc);

        // 1 kHz, -6 dBFS: soft Class-A clipping knee (~0.10 dB comp, THD ~ 0.74%, H3 overtakes H2)
        let comp_1k = r_1k_18.gain_db - r_1k_6.gain_db;
        assert!((0.05..=0.18).contains(&comp_1k), "1k -6 compression dB: {comp_1k:.3}");
        assert!((0.50..=1.00).contains(&r_1k_6.thd_pct), "1k -6 THD%: {:.4}", r_1k_6.thd_pct);
        assert!((-47.5..=-41.0).contains(&r_1k_6.h3_dbc), "1k -6 H3: {:.2}", r_1k_6.h3_dbc);
        assert!(r_1k_6.h3_dbc > r_1k_6.h2_dbc + 5.0, "1k -6 H3 must overtake H2");

        // 100 Hz: clean at -18 dBFS, strong Jensen LF core hysteresis at -6 dBFS
        assert!((0.040..=0.070).contains(&r_100_18.thd_pct), "100Hz -18 THD%: {:.4}", r_100_18.thd_pct);
        assert!((0.95..=1.65).contains(&r_100_6.thd_pct), "100Hz -6 THD%: {:.4}", r_100_6.thd_pct);
        assert!((-44.5..=-38.5).contains(&r_100_6.h2_dbc), "100Hz -6 H2: {:.2}", r_100_6.h2_dbc);
        assert!((-45.0..=-39.0).contains(&r_100_6.h3_dbc), "100Hz -6 H3: {:.2}", r_100_6.h3_dbc);
    }
}

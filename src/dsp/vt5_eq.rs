//! Double-precision (`f64`) coupled passive LCR equalizer for the **D.W. Fearn VT-5** mode.
//!
//! Models the 5-band passive LCR ladder (Low Boost, Low Cut, Mid Cut series-RLC notch,
//! High Boost tapped inductor with continuous Q damping, and High Cut shelf) using a
//! singularity-free 2x2 Trapezoidal MNA/ZDF solver for `(V_A, V_B)` with exact
//! `-21.462155 dB` flat insertion loss, static coefficient caching, and `< 1e-25`
//! denormal sanitization.

use std::f64::consts::PI;

const VT5_R_HB_POT: f64 = 10_000.0;
const VT5_R_HC_POT: f64 = 1_000.0;
const VT5_R_12K: f64 = 12_000.0;

/// Exact analytical flat divider insertion loss (dB) matching `10k : (1k || 12k)`.
pub const VT5_PASSIVE_INSERTION_LOSS_DB: f64 = 21.462155050449326;

const VT5_LB_R_MAX: f64 = 69_828.96;
const VT5_LC_R_MAX: f64 = 160_000.0;

const VT5_MC_R_DCR: f64 = 270.0;
const VT5_MC_R_SCALE: f64 = 1_000.0;
const VT5_MC_Z_CHAR: f64 = 1_750.0;

const VT5_HB_R_DCR: f64 = 450.0;
const VT5_HB_R_BW_POT: f64 = 2_440.0;

#[inline(always)]
fn sanitize_state(v: f64) -> f64 {
    let a = v.abs();
    if (1e-25..f64::INFINITY).contains(&a) {
        v
    } else {
        0.0
    }
}

/// Smooth strictly monotonic pot taper (`0.0 -> 0.0`, `1.0 -> 1.0`).
#[inline]
fn smooth_pot(t: f64, p: f64, q: f64, a: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    if t <= 0.0 {
        return 0.0;
    }
    if t >= 1.0 {
        return 1.0;
    }
    let tp = t.powf(p);
    let oq = (1.0 - t).powf(q);
    tp / (tp + a * oq)
}

#[inline]
fn vt5_lb_cap(f_hz: f64) -> f64 {
    if f_hz <= 30.0 {
        1.8263e-6
    } else if f_hz <= 50.0 {
        0.8510e-6
    } else if f_hz <= 80.0 {
        0.6337e-6
    } else if f_hz <= 120.0 {
        0.4011e-6
    } else {
        0.2939e-6
    }
}

#[inline]
fn vt5_lc_cap(f_hz: f64) -> f64 {
    if f_hz <= 35.0 {
        0.09100e-6
    } else if f_hz <= 70.0 {
        0.07100e-6
    } else if f_hz <= 250.0 {
        0.02780e-6
    } else {
        0.00725e-6
    }
}

#[inline]
fn vt5_hb_z_char(f_hz: f64) -> f64 {
    if f_hz <= 2_250.0 {
        950.0
    } else if f_hz <= 3_500.0 {
        2_790.0
    } else if f_hz <= 4_500.0 {
        1_990.0
    } else if f_hz <= 6_500.0 {
        3_070.0
    } else if f_hz <= 9_000.0 {
        2_760.0
    } else if f_hz <= 11_000.0 {
        2_140.0
    } else if f_hz <= 14_000.0 {
        2_300.0
    } else {
        5_080.0
    }
}

#[inline]
fn vt5_hc_rc(f_hz: f64) -> (f64, f64) {
    if f_hz <= 2_850.0 {
        (153.0e-9, 160.0)
    } else if f_hz <= 7_000.0 {
        (54.0e-9, 170.0)
    } else if f_hz <= 19_000.0 {
        (31.0e-9, 135.0)
    } else {
        (9.0e-9, 280.0)
    }
}

/// Snapshot of smoothed VT-5 EQ parameters for one sample (or block).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vt5EqSettings {
    pub low_boost_freq_hz: f64,
    pub low_boost_db: f32,
    pub low_cut_freq_hz: f64,
    pub low_cut_db: f32,
    pub mid_cut_freq_hz: f64,
    pub mid_cut_db: f32,
    pub high_boost_freq_hz: f64,
    pub high_boost_db: f32,
    pub hf_q: f32,
    pub high_cut_freq_hz: f64,
    pub high_cut_db: f32,
}

impl Default for Vt5EqSettings {
    fn default() -> Self {
        Self {
            low_boost_freq_hz: 20.0,
            low_boost_db: 0.0,
            low_cut_freq_hz: 30.0,
            low_cut_db: 0.0,
            mid_cut_freq_hz: 200.0,
            mid_cut_db: 0.0,
            high_boost_freq_hz: 1_500.0,
            high_boost_db: 0.0,
            hf_q: 0.6,
            high_cut_freq_hz: 1_700.0,
            high_cut_db: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct Vt5EqCoeffs {
    // High Boost bridge + tapped RLC (V_in <-> V_whb <-> V_A)
    r1: f64,
    z_hb_par: f64,
    g_hb: f64,
    k_hb: f64,
    g_hb_rlc: f64,
    rl_hb: f64,
    rc_hb: f64,
    // High Cut pot + RC shelf (V_A <-> V_whc <-> V_B)
    r3: f64,
    z_hc_par: f64,
    g_hc: f64,
    k_hc: f64,
    rc_hc: f64,
    g_hc_rc: f64,
    // Mid Cut passive series-RLC shunt (V_A <-> V_B)
    mc_active: bool,
    g_mc_rlc: f64,
    rl_mc: f64,
    rc_mc: f64,
    // Low Cut R_la || C_la + 12 kΩ (V_A <-> V_out <-> V_B)
    r_la: f64,
    g_cla: f64,
    g_la_br: f64,
    k_la: f64,
    // Low Boost R_lb || C_lb (V_B <-> GND)
    r_lb: f64,
    g_clb: f64,
    z_lb: f64,
    // Closed-form 2x2 Cramer matrix entries for (V_A, V_B)
    a11: f64,
    a12: f64,
    a21: f64,
    a22: f64,
    inv_det: f64,
}

impl Vt5EqCoeffs {
    fn compute(fs: f64, s: &Vt5EqSettings) -> Self {
        let nyquist_guard = 0.45 * fs;

        // 1. High Boost 10 kΩ bridge + tapped inductor + continuous Q damping (0.6 Broad .. 1.7 Sharp)
        let hb_norm = (s.high_boost_db as f64 / 14.0).clamp(0.0, 1.0);
        let b = smooth_pot(hb_norm, 0.9315, 1.2712, 0.4370);
        let q_clamped = (s.hf_q as f64).clamp(0.6, 1.7);
        let u_damp = ((1.7 - q_clamped) / (1.7 - 0.6)).clamp(0.0, 1.0);
        let r_s = VT5_HB_R_DCR + u_damp.powf(0.815) * VT5_HB_R_BW_POT;

        let r1 = (1.0 - b) * VT5_R_HB_POT;
        let r2 = b * VT5_R_HB_POT;
        let f_hb = s.high_boost_freq_hz.clamp(200.0, nyquist_guard);
        let w0_hb = 2.0 * fs * (PI * f_hb / fs).tan();
        let l_hb = vt5_hb_z_char(f_hb) / w0_hb;
        let c_hb = 1.0 / (w0_hb * w0_hb * l_hb);
        let rl_hb = 2.0 * fs * l_hb;
        let rc_hb = 1.0 / (2.0 * fs * c_hb);
        let g_hb_rlc = 1.0 / (r_s + rl_hb + rc_hb);

        let z_hb_par = if r2 > 0.0 {
            r2 / (1.0 + r2 * g_hb_rlc)
        } else {
            0.0
        };
        let g_hb = 1.0 / (r1 + z_hb_par);
        let k_hb = g_hb * z_hb_par;

        // 2. High Cut 1 kΩ pot + per-tap R_hc_ser + C_hc (V_A <-> V_B)
        let hc_norm = (s.high_cut_db as f64 / 14.0).clamp(0.0, 1.0);
        let h = smooth_pot(hc_norm, 0.65, 1.20, 0.60);
        let r3 = (1.0 - h) * VT5_R_HC_POT;
        let r4 = h * VT5_R_HC_POT;
        let (c_hc_nom, r_hc_ser) = vt5_hc_rc(s.high_cut_freq_hz);
        let f_hc_warp = s.high_cut_freq_hz.min(20_000.0).clamp(500.0, nyquist_guard);
        let x_hc = PI * f_hc_warp / fs;
        let c_hc = c_hc_nom * (x_hc / x_hc.tan());
        let rc_hc = 1.0 / (2.0 * fs * c_hc);
        let g_hc_rc = 1.0 / (r_hc_ser + rc_hc);

        let z_hc_par = if r4 > 0.0 {
            r4 / (1.0 + r4 * g_hc_rc)
        } else {
            0.0
        };
        let g_hc = 1.0 / (r3 + z_hc_par);
        let k_hc = g_hc * z_hc_par;

        // 3. Mid Cut passive series-RLC shunt across V_A <-> V_B
        let mc_norm = (s.mid_cut_db as f64 / 16.0).clamp(0.0, 1.0);
        let m = smooth_pot(mc_norm, 0.50, 1.90, 3.00);
        let mc_active = m > 1e-6;
        let f_mc = s.mid_cut_freq_hz.clamp(80.0, nyquist_guard);
        let w0_mc = 2.0 * fs * (PI * f_mc / fs).tan();
        let l_mc = VT5_MC_Z_CHAR / w0_mc;
        let c_mc = 1.0 / (w0_mc * w0_mc * l_mc);
        let rl_mc = 2.0 * fs * l_mc;
        let rc_mc = 1.0 / (2.0 * fs * c_mc);
        let g_mc_rlc = if mc_active {
            let r_mc = VT5_MC_R_DCR + ((1.0 - m) / m) * VT5_MC_R_SCALE;
            1.0 / (r_mc + rl_mc + rc_mc)
        } else {
            0.0
        };

        // 4. Low Cut R_la || C_la + 12 kΩ (V_A <-> V_out <-> V_B)
        let lc_norm = (s.low_cut_db as f64 / 18.0).clamp(0.0, 1.0);
        let r_la = smooth_pot(lc_norm, 0.80, 1.40, 7.50) * VT5_LC_R_MAX;
        let c_la = vt5_lc_cap(s.low_cut_freq_hz);
        let g_cla = 2.0 * fs * c_la;
        let z_la = if r_la > 0.0 {
            r_la / (1.0 + r_la * g_cla)
        } else {
            0.0
        };
        let g_la_br = 1.0 / (VT5_R_12K + z_la);
        let k_la = g_la_br * z_la;

        let g_ab = g_hc + g_la_br;

        // 5. Low Boost R_lb || C_lb (V_B <-> GND)
        let lb_norm = (s.low_boost_db as f64 / 16.0).clamp(0.0, 1.0);
        let r_lb = smooth_pot(lb_norm, 0.1615, 2.5190, 162.2580) * VT5_LB_R_MAX;
        let c_lb = vt5_lb_cap(s.low_boost_freq_hz);
        let g_clb = 2.0 * fs * c_lb;
        let z_lb = if r_lb > 0.0 {
            r_lb / (1.0 + r_lb * g_clb)
        } else {
            0.0
        };

        // 6. Closed-form 2x2 MNA conductance matrix for (V_A, V_B)
        //    Mid Cut shunts V_A <-> GND so simultaneous LB + MC locks the notch at f_mc.
        let a11 = g_hb + g_ab + g_mc_rlc;
        let a12 = -g_ab;
        let a21 = -z_lb * g_ab;
        let a22 = 1.0 + z_lb * g_ab;
        let inv_det = 1.0 / (a11 * a22 - a12 * a21);

        Self {
            r1,
            z_hb_par,
            g_hb,
            k_hb,
            g_hb_rlc,
            rl_hb,
            rc_hb,
            r3,
            z_hc_par,
            g_hc,
            k_hc,
            rc_hc,
            g_hc_rc,
            mc_active,
            g_mc_rlc,
            rl_mc,
            rc_mc,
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

/// Single-channel coupled passive VT-5 equalizer state (zero heap allocations).
#[derive(Debug, Clone)]
pub struct Vt5PassiveEqChannel {
    s_la: f64,
    s_lb: f64,
    s_l_hb: f64,
    s_c_hb: f64,
    s_l_mc: f64,
    s_c_mc: f64,
    s_hc: f64,
    cached_fs: f64,
    cached_settings: Vt5EqSettings,
    coeffs: Vt5EqCoeffs,
}

impl Vt5PassiveEqChannel {
    pub fn new(_host_sample_rate: f64) -> Self {
        Self {
            s_la: 0.0,
            s_lb: 0.0,
            s_l_hb: 0.0,
            s_c_hb: 0.0,
            s_l_mc: 0.0,
            s_c_mc: 0.0,
            s_hc: 0.0,
            cached_fs: -1.0,
            cached_settings: Vt5EqSettings::default(),
            coeffs: Vt5EqCoeffs::default(),
        }
    }

    pub fn set_sample_rate(&mut self, _host_sample_rate: f64) {
        self.cached_fs = -1.0;
        self.reset();
    }

    pub fn reset(&mut self) {
        self.s_la = 0.0;
        self.s_lb = 0.0;
        self.s_l_hb = 0.0;
        self.s_c_hb = 0.0;
        self.s_l_mc = 0.0;
        self.s_c_mc = 0.0;
        self.s_hc = 0.0;
    }

    /// Updates cached ZDF/MNA coefficients when sample rate or settings change.
    #[inline(always)]
    pub fn ensure_coeffs(&mut self, fs: f64, s: &Vt5EqSettings) {
        if fs != self.cached_fs || *s != self.cached_settings {
            self.coeffs = Vt5EqCoeffs::compute(fs, s);
            self.cached_fs = fs;
            self.cached_settings = *s;
        }
    }

    /// Solves one sample using the already-cached VT-5 passive EQ coefficients.
    #[inline(always)]
    pub fn process_cached(&mut self, x: f64) -> f64 {
        let x = sanitize_state(x);
        let c = &self.coeffs;

        // 1. Companion-model history currents and closed-form 2x2 solve for (V_A, V_B).
        let i_h_hb = c.g_hb_rlc * (self.s_l_hb - self.s_c_hb);
        let i_h_hc = -c.g_hc_rc * self.s_hc;
        let i_h_mc = if c.mc_active {
            c.g_mc_rlc * (self.s_l_mc - self.s_c_mc)
        } else {
            0.0
        };
        let i_h_ab = c.k_hc * i_h_hc - c.k_la * self.s_la;

        let b1 = c.g_hb * x + c.k_hb * i_h_hb - i_h_ab - i_h_mc;
        let b2 = c.z_lb * (i_h_ab + self.s_lb);
        let v_a = (b1 * c.a22 - c.a12 * b2) * c.inv_det;
        let v_b = (c.a11 * b2 - b1 * c.a21) * c.inv_det;

        // 2. Unloaded output voltage at the 12 kΩ / Low Cut junction.
        let i_la = c.g_la_br * (v_a - v_b) - c.k_la * self.s_la;
        let v_out = v_b + VT5_R_12K * i_la;

        // 3. Exact Trapezoidal companion-model reactive state updates.
        let v_whb = c.g_hb * (c.z_hb_par * x + c.r1 * v_a - c.r1 * c.z_hb_par * i_h_hb);
        let i_hb = c.g_hb_rlc * (v_whb - v_a + self.s_l_hb - self.s_c_hb);
        self.s_l_hb = sanitize_state(2.0 * c.rl_hb * i_hb - self.s_l_hb);
        self.s_c_hb = sanitize_state(2.0 * c.rc_hb * i_hb + self.s_c_hb);

        let v_whc = c.g_hc * (c.z_hc_par * v_a + c.r3 * v_b - c.r3 * c.z_hc_par * i_h_hc);
        let i_hc = c.g_hc_rc * (v_whc - v_b - self.s_hc);
        self.s_hc = sanitize_state(2.0 * c.rc_hc * i_hc + self.s_hc);

        if c.mc_active {
            let i_mc = c.g_mc_rlc * (v_a + self.s_l_mc - self.s_c_mc);
            self.s_l_mc = sanitize_state(2.0 * c.rl_mc * i_mc - self.s_l_mc);
            self.s_c_mc = sanitize_state(2.0 * c.rc_mc * i_mc + self.s_c_mc);
        } else {
            self.s_l_mc = 0.0;
            self.s_c_mc = 0.0;
        }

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

    /// Solves one sample of the 5-band coupled VT-5 passive LCR network at rate `fs`.
    /// Output includes the natural `-21.462155 dB` passive divider insertion loss.
    #[inline(always)]
    pub fn process_at_rate(&mut self, x: f64, fs: f64, s: &Vt5EqSettings) -> f64 {
        self.ensure_coeffs(fs, s);
        self.process_cached(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Vt5ChannelDsp;
    use crate::params::Oversampling;

    fn measure_vt5_db(freq_hz: f64, settings: &Vt5EqSettings) -> f64 {
        let sr = 48_000.0;
        let mut dsp = Vt5ChannelDsp::new(sr);
        let amp = 10.0_f64.powf(-18.0 / 20.0);
        let settle = 24_000usize;
        let n_fft = 24_000usize;

        let mut re = 0.0;
        let mut im = 0.0;
        for n in 0..(settle + n_fft) {
            let x = amp * (2.0 * PI * freq_hz * n as f64 / sr).sin();
            let y = dsp.process_simple(x, Oversampling::X2, true, settings, 0.0, 0.0);
            assert!(y.is_finite(), "Non-finite VT-5 output at sample {n}: {y}");
            if n >= settle {
                let k = n - settle;
                let ang = 2.0 * PI * freq_hz * k as f64 / sr;
                re += y * ang.cos();
                im += y * ang.sin();
            }
        }
        let mag = (2.0 * re.hypot(im) / n_fft as f64).max(1e-12);
        20.0 * (mag / amp).log10()
    }

    #[test]
    fn vt5_flat_voicing_test() {
        let flat = Vt5EqSettings::default();
        for (f, tgt) in [
            (20.0, 0.140),
            (50.0, -0.139),
            (100.0, -0.018),
            (1_000.0, 0.236),
            (10_000.0, 0.779),
            (20_000.0, 0.790),
        ] {
            let db = measure_vt5_db(f, &flat);
            assert!(
                (db - tgt).abs() <= 0.15,
                "VT-5 Flat @ {f} Hz must be {tgt:+.3} ±0.15 dB, got {db:+.3} dB"
            );
        }
    }

    #[test]
    fn vt5_low_boost_taps_and_taper_test() {
        let flat_1k = measure_vt5_db(1_000.0, &Vt5EqSettings::default());

        for (tap, t20, ttap, t2tap) in [
            (20.0, 12.10, 12.10, 7.90),
            (40.0, 15.35, 12.62, 8.41),
            (60.0, 16.08, 12.06, 7.59),
            (100.0, 16.78, 11.83, 7.20),
            (140.0, 17.03, 11.72, 7.04),
        ] {
            let s = Vt5EqSettings {
                low_boost_freq_hz: tap,
                low_boost_db: 16.0,
                ..Default::default()
            };
            let g20 = measure_vt5_db(20.0, &s) - flat_1k;
            let gtap = measure_vt5_db(tap, &s) - flat_1k;
            let g2tap = measure_vt5_db(2.0 * tap, &s) - flat_1k;
            assert!(
                (g20 - t20).abs() <= 0.35,
                "VT-5 LB tap {tap} Hz @ 20 Hz: expected {t20:+.2} ±0.35, got {g20:+.3}"
            );
            assert!(
                (gtap - ttap).abs() <= 0.35,
                "VT-5 LB tap {tap} Hz @ {tap} Hz: expected {ttap:+.2} ±0.35, got {gtap:+.3}"
            );
            assert!(
                (g2tap - t2tap).abs() <= 0.35,
                "VT-5 LB tap {tap} Hz @ {} Hz: expected {t2tap:+.2} ±0.35, got {g2tap:+.3}",
                2.0 * tap
            );
        }

        for (dial, t20, t60) in [
            (4.0_f32, 4.24_f64, 3.94_f64),
            (8.0, 8.81, 8.18),
            (12.0, 14.45, 11.60),
            (16.0, 16.08, 12.06),
        ] {
            let s = Vt5EqSettings {
                low_boost_freq_hz: 60.0,
                low_boost_db: dial,
                ..Default::default()
            };
            let g20 = measure_vt5_db(20.0, &s) - flat_1k;
            let g60 = measure_vt5_db(60.0, &s) - flat_1k;
            assert!(
                (g20 - t20).abs() <= 0.35,
                "VT-5 LB 60Hz dial={dial} @ 20 Hz: expected {t20:+.2} ±0.35, got {g20:+.3}"
            );
            assert!(
                (g60 - t60).abs() <= 0.35,
                "VT-5 LB 60Hz dial={dial} @ 60 Hz: expected {t60:+.2} ±0.35, got {g60:+.3}"
            );
        }
    }

    #[test]
    fn vt5_low_cut_taps_and_taper_test() {
        let flat_1k = measure_vt5_db(1_000.0, &Vt5EqSettings::default());

        for (tap, t20, ttap, t2tap) in [
            (30.0, -16.15, -13.65, -8.34),
            (40.0, -18.03, -13.77, -8.43),
            (100.0, -21.48, -13.70, -8.46),
            (400.0, -22.50, -13.17, -7.97),
        ] {
            let s = Vt5EqSettings {
                low_cut_freq_hz: tap,
                low_cut_db: 18.0,
                ..Default::default()
            };
            let g20 = measure_vt5_db(20.0, &s) - flat_1k;
            let gtap = measure_vt5_db(tap, &s) - flat_1k;
            let g2tap = measure_vt5_db(2.0 * tap, &s) - flat_1k;
            assert!(
                (g20 - t20).abs() <= 0.35,
                "VT-5 LC tap {tap} Hz @ 20 Hz: expected {t20:+.2} ±0.35, got {g20:+.3}"
            );
            assert!(
                (gtap - ttap).abs() <= 0.35,
                "VT-5 LC tap {tap} Hz @ {tap} Hz: expected {ttap:+.2} ±0.35, got {gtap:+.3}"
            );
            assert!(
                (g2tap - t2tap).abs() <= 0.35,
                "VT-5 LC tap {tap} Hz @ {} Hz: expected {t2tap:+.2} ±0.35, got {g2tap:+.3}",
                2.0 * tap
            );
        }

        for (dial, t20, t100) in [
            (4.5_f32, -5.14_f64, -5.19_f64),
            (9.0, -10.00, -9.37),
            (13.5, -15.81, -12.59),
            (18.0, -21.48, -13.70),
        ] {
            let s = Vt5EqSettings {
                low_cut_freq_hz: 100.0,
                low_cut_db: dial,
                ..Default::default()
            };
            let g20 = measure_vt5_db(20.0, &s) - flat_1k;
            let g100 = measure_vt5_db(100.0, &s) - flat_1k;
            assert!(
                (g20 - t20).abs() <= 0.35,
                "VT-5 LC 100Hz dial={dial} @ 20 Hz: expected {t20:+.2} ±0.35, got {g20:+.3}"
            );
            assert!(
                (g100 - t100).abs() <= 0.35,
                "VT-5 LC 100Hz dial={dial} @ 100 Hz: expected {t100:+.2} ±0.35, got {g100:+.3}"
            );
        }
    }

    #[test]
    fn vt5_mid_cut_taps_and_taper_test() {
        let flat_1k = measure_vt5_db(1_000.0, &Vt5EqSettings::default());

        for (tap, tlo, tmid, thi) in [
            (200.0, -1.05, -12.57, -0.94),
            (300.0, -0.95, -12.55, -0.83),
            (400.0, -0.93, -12.52, -0.77),
            (500.0, -0.93, -12.41, -0.67),
            (600.0, -0.98, -12.47, -0.71),
            (700.0, -0.86, -12.44, -0.54),
        ] {
            let s = Vt5EqSettings {
                mid_cut_freq_hz: tap,
                mid_cut_db: 16.0,
                ..Default::default()
            };
            let glo = measure_vt5_db(0.5 * tap, &s) - flat_1k;
            let gmid = measure_vt5_db(tap, &s) - flat_1k;
            let ghi = measure_vt5_db(2.0 * tap, &s) - flat_1k;
            assert!(
                (glo - tlo).abs() <= 0.35,
                "VT-5 MC {tap} Hz @ 0.5x: expected {tlo:+.2} ±0.35, got {glo:+.3}"
            );
            assert!(
                (gmid - tmid).abs() <= 0.35,
                "VT-5 MC {tap} Hz @ center: expected {tmid:+.2} ±0.35, got {gmid:+.3}"
            );
            assert!(
                (ghi - thi).abs() <= 0.35,
                "VT-5 MC {tap} Hz @ 2x: expected {thi:+.2} ±0.35, got {ghi:+.3}"
            );
        }

        for (dial, tgt) in [(4.0_f32, -2.20_f64), (8.0, -4.23), (12.0, -8.67), (16.0, -12.52)] {
            let s = Vt5EqSettings {
                mid_cut_freq_hz: 400.0,
                mid_cut_db: dial,
                ..Default::default()
            };
            let g = measure_vt5_db(400.0, &s) - flat_1k;
            assert!(
                (g - tgt).abs() <= 0.35,
                "VT-5 MC 400Hz dial={dial}: expected {tgt:+.2} ±0.35, got {g:+.3}"
            );
        }
    }

    #[test]
    fn vt5_high_boost_q_taps_and_taper_test() {
        let flat_1k = measure_vt5_db(1_000.0, &Vt5EqSettings::default());

        // Continuous Q sweep @ 8 kHz max boost
        for (q, t8k, t2k5) in [
            (0.60_f32, 11.21_f64, 4.80_f64),
            (0.75, 11.58, 4.77),
            (0.90, 12.21, 4.73),
            (1.00, 12.85, 4.68),
            (1.14, 13.34, 4.65),
            (1.30, 13.94, 4.60),
            (1.50, 15.34, 4.48),
            (1.70, 18.22, 4.27),
        ] {
            let s = Vt5EqSettings {
                high_boost_freq_hz: 8_000.0,
                high_boost_db: 14.0,
                hf_q: q,
                ..Default::default()
            };
            let g8 = measure_vt5_db(8_000.0, &s) - flat_1k;
            let g25 = measure_vt5_db(2_500.0, &s) - flat_1k;
            assert!(
                (g8 - t8k).abs() <= 0.35,
                "VT-5 HB Q={q:.2} @ 8k: expected {t8k:+.2} ±0.35, got {g8:+.3}"
            );
            assert!(
                (g25 - t2k5).abs() <= 0.35,
                "VT-5 HB Q={q:.2} @ 2.5k: expected {t2k5:+.2} ±0.35, got {g25:+.3}"
            );
        }

        // All 8 High Boost taps at Broad (Q=0.6) & Medium (Q=1.0)
        for (tap, sk_f, p06, s06, p10, s10) in [
            (1_500.0, 524.0, 10.78, 9.05, 12.39, 9.87),
            (3_000.0, 1_050.0, 11.14, 5.09, 12.77, 5.02),
            (4_000.0, 1_400.0, 11.12, 6.82, 12.76, 6.96),
            (5_000.0, 1_750.0, 10.99, 4.91, 12.62, 4.82),
            (8_000.0, 2_800.0, 11.21, 5.50, 12.85, 5.43),
            (10_000.0, 3_500.0, 11.29, 6.56, 12.93, 6.61),
            (12_000.0, 4_200.0, 11.01, 6.26, 12.55, 6.27),
            (16_000.0, 5_600.0, 11.11, 2.74, 12.71, 2.60),
        ] {
            for (q, tp, ts) in [(0.6_f32, p06, s06), (1.0_f32, p10, s10)] {
                let s = Vt5EqSettings {
                    high_boost_freq_hz: tap,
                    high_boost_db: 14.0,
                    hf_q: q,
                    ..Default::default()
                };
                let gp = measure_vt5_db(tap, &s) - flat_1k;
                let gs = measure_vt5_db(sk_f, &s) - flat_1k;
                assert!(
                    (gp - tp).abs() <= 0.35,
                    "VT-5 HB tap {tap} Q={q} peak: expected {tp:+.2} ±0.35, got {gp:+.3}"
                );
                assert!(
                    (gs - ts).abs() <= 0.35,
                    "VT-5 HB tap {tap} Q={q} skirt@{sk_f}: expected {ts:+.2} ±0.35, got {gs:+.3}"
                );
            }
        }

        // Taper sweep @ 8 kHz, Q=0.6
        for (dial, tgt) in [(3.5_f32, 3.27_f64), (7.0, 6.37), (10.5, 9.20), (14.0, 11.21)] {
            let s = Vt5EqSettings {
                high_boost_freq_hz: 8_000.0,
                high_boost_db: dial,
                hf_q: 0.6,
                ..Default::default()
            };
            let g = measure_vt5_db(8_000.0, &s) - flat_1k;
            assert!(
                (g - tgt).abs() <= 0.35,
                "VT-5 HB 8k Q=0.6 dial={dial}: expected {tgt:+.2} ±0.35, got {g:+.3}"
            );
        }
    }

    #[test]
    fn vt5_high_cut_taps_and_taper_test() {
        let flat_1k = measure_vt5_db(1_000.0, &Vt5EqSettings::default());

        for (tap, f_mid, t_mid, t_20k) in [
            (1_700.0, 1_700.0, -5.17, -15.08),
            (4_000.0, 4_000.0, -3.94, -13.11),
            (10_000.0, 10_000.0, -5.92, -11.13),
            (28_000.0, 10_000.0, -0.60, -3.19),
        ] {
            let s = Vt5EqSettings {
                high_cut_freq_hz: tap,
                high_cut_db: 14.0,
                ..Default::default()
            };
            let gm = measure_vt5_db(f_mid, &s) - flat_1k;
            let g20 = measure_vt5_db(20_000.0, &s) - flat_1k;
            assert!(
                (gm - t_mid).abs() <= 0.35,
                "VT-5 HC tap {tap} @ {f_mid} Hz: expected {t_mid:+.2} ±0.35, got {gm:+.3}"
            );
            assert!(
                (g20 - t_20k).abs() <= 0.35,
                "VT-5 HC tap {tap} @ 20 kHz: expected {t_20k:+.2} ±0.35, got {g20:+.3}"
            );
        }

        for (dial, tgt) in [(3.5_f32, -2.45_f64), (7.0, -5.26), (10.5, -8.29), (14.0, -11.13)] {
            let s = Vt5EqSettings {
                high_cut_freq_hz: 10_000.0,
                high_cut_db: dial,
                ..Default::default()
            };
            let g = measure_vt5_db(20_000.0, &s) - flat_1k;
            assert!(
                (g - tgt).abs() <= 0.35,
                "VT-5 HC 10k dial={dial} @ 20 kHz: expected {tgt:+.2} ±0.35, got {g:+.3}"
            );
        }
    }
}

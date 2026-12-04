//! Dedicated 2-stage Class-A 6072A Single-Ended Triode & Jensen Output Transformer
//! analog stage for the **D.W. Fearn VT-5** mode (completely isolated from `analog_stage.rs`).
//!
//! Physical post-EQ signal path (matching MixWave D.W. Fearn VT-5 ground-truth):
//! `vt5_input_db` (clean linear drive) -> `[VT-5 Passive LCR EQ]` -> Post-EQ Makeup Gain ->
//! Air Lift High Shelf (`1590.5 Hz`, `+0.78 dB`) -> Stage 1: Dynamic Grid-Leak 6072A Triode
//! (`tau = 30 ms` implicit-Euler RC + softplus grid diode + Child-Langmuir plate curve) ->
//! LF Pole/Zero Contour (`15–17.4 Hz`) -> Stage 2: ZDF Nonlinear Jensen Output Transformer Core +
//! 2nd-Order Subsonic Coupling (`5.83 Hz`) -> Host-Rate `0.35 Hz` DC Blocker -> `Output Trim`.

use crate::dsp::vt5_eq::VT5_PASSIVE_INSERTION_LOSS_DB;
use std::f64::consts::PI;
use std::sync::OnceLock;

// Linear voicing constants (3 Hz - 20 kHz @ -18 dBFS)
const VT5_DC_BLOCK_HZ: f64 = 0.35;
const VT5_AIR_F_HZ: f64 = 1_590.511_1;
const VT5_AIR_GAIN_DB: f64 = 0.7797;
const VT5_PRE_GAIN_OFFSET_DB: f64 = 0.0179;

const VT5_LF_FZ_HZ: f64 = 17.4371;
const VT5_LF_QZ: f64 = 0.8166;
const VT5_LF_FP_HZ: f64 = 14.9638;
const VT5_LF_QP: f64 = 0.7658;

const VT5_HP_F_HZ: f64 = 5.8337;
const VT5_HP_Q: f64 = 0.6811;

// Stage 1: Dynamic Grid-Leak 6072A Class-A Triode (with Class-A positive plate-cutoff ceiling)
const VT5_V_TH: f64 = 0.369_878;
const VT5_W_D: f64 = 0.020_971;
const VT5_GRID_Z_CUT: f64 = -14.0 * VT5_W_D;
const VT5_K_D: f64 = 0.456_005;
const VT5_K_CHARGE: f64 = 37.123_746;
const VT5_TAU_SEC: f64 = 0.032_0;
const VT5_C2_T: f64 = 0.003_350;
const VT5_C3_T: f64 = 0.009_400;
const VT5_KP_T: f64 = 0.041_971;
const VT5_VP0_T: f64 = 0.250_000;
const VT5_WP_T: f64 = 0.204_051;
const VT5_Y_MAX: f64 = 1.741_316;
const VT5_W_CEIL: f64 = 0.139_931;
const VT5_K_CS: f64 = 0.012_902;
const VT5_Y_NEG_FLOOR: f64 = 6.5;
const VT5_W_NEG_FLOOR: f64 = 0.35;
const VT5_K_NEG_SLOPE: f64 = 0.002;

// Stage 2: ZDF Nonlinear Jensen Output Transformer Core (strictly passive h'(phi) >= 0)
const VT5_CORE_W_NORM: f64 = 2.0 * PI * 15.0;
const VT5_CORE_C3P: f64 = 0.123_635;
const VT5_CORE_C2SP: f64 = 0.837_046;
const VT5_CORE_C2SN: f64 = 46.496_302;
const VT5_CORE_UF_TH: f64 = 0.390_000;

const PLATE_LUT_MIN: f64 = -6.0;
const PLATE_LUT_MAX: f64 = 6.0;
const PLATE_LUT_SEGS: usize = 384; // DX = 12.0 / 384.0 = 0.03125 (1/32 exact), knot 192 == 0.0
const PLATE_LUT_LEN: usize = PLATE_LUT_SEGS + 1;
static PLATE_LUT: OnceLock<([f64; PLATE_LUT_LEN], [f64; PLATE_LUT_LEN])> = OnceLock::new();

#[inline(always)]
fn sanitize_f64(v: f64) -> f64 {
    let a = v.abs();
    if (1e-25..f64::INFINITY).contains(&a) {
        v
    } else {
        0.0
    }
}

#[inline(always)]
fn softplus_w(z: f64, w: f64) -> f64 {
    let t = z / w;
    if t > 30.0 {
        z
    } else if t < -30.0 {
        0.0
    } else {
        w * t.exp().ln_1p()
    }
}

#[derive(Debug, Clone, Copy)]
struct PlateZeroOffsets {
    base_p: f64,
    d_pos0_p: f64,
    y_cut0: f64,
    y_neg0: f64,
}

impl PlateZeroOffsets {
    fn compute() -> Self {
        let s0_p = softplus_w(-VT5_VP0_T, VT5_WP_T);
        let sig0_p = 1.0 / (1.0 + (VT5_VP0_T / VT5_WP_T).min(30.0).exp());
        let denom0 = 1.0 + 0.25 * s0_p;
        let d_pos0_p = (s0_p * (2.0 + 0.25 * s0_p) / (denom0 * denom0)) * sig0_p;
        let base_p = (s0_p * s0_p) / denom0;
        let sp_c0 = softplus_w(VT5_Y_MAX, VT5_W_CEIL);
        let y_cut0 = VT5_Y_MAX - (1.0 - VT5_K_CS) * sp_c0 - VT5_K_CS * VT5_Y_MAX;
        let sp_neg0 = softplus_w(VT5_Y_NEG_FLOOR, VT5_W_NEG_FLOOR);
        let y_neg0 = (1.0 - VT5_K_NEG_SLOPE) * sp_neg0 + VT5_K_NEG_SLOPE * VT5_Y_NEG_FLOOR
            - VT5_Y_NEG_FLOOR;
        Self {
            base_p,
            d_pos0_p,
            y_cut0,
            y_neg0,
        }
    }
}

#[inline(always)]
fn plate_exact(v_g: f64, z: PlateZeroOffsets) -> f64 {
    let pos_term = if v_g - VT5_VP0_T < -18.0 * VT5_WP_T {
        -z.base_p - z.d_pos0_p * v_g
    } else {
        let sp = softplus_w(v_g - VT5_VP0_T, VT5_WP_T);
        (sp * sp) / (1.0 + 0.25 * sp) - z.base_p - z.d_pos0_p * v_g
    };
    let v2 = v_g * v_g;
    let y_base =
        v_g - (VT5_C2_T * v2 + VT5_C3_T * v2 * v_g) / (1.0 + 0.12 * v2) - VT5_KP_T * pos_term;
    let sp_c = softplus_w(VT5_Y_MAX - y_base, VT5_W_CEIL);
    let y_cut = (VT5_Y_MAX - (1.0 - VT5_K_CS) * sp_c + VT5_K_CS * (y_base - VT5_Y_MAX)) - z.y_cut0;
    let z_neg = y_cut + VT5_Y_NEG_FLOOR;
    let sp_neg = softplus_w(z_neg, VT5_W_NEG_FLOOR);
    ((1.0 - VT5_K_NEG_SLOPE) * sp_neg + VT5_K_NEG_SLOPE * z_neg - VT5_Y_NEG_FLOOR) - z.y_neg0
}

fn init_plate_lut(z: PlateZeroOffsets) -> &'static ([f64; PLATE_LUT_LEN], [f64; PLATE_LUT_LEN]) {
    PLATE_LUT.get_or_init(|| {
        const DX: f64 = (PLATE_LUT_MAX - PLATE_LUT_MIN) / (PLATE_LUT_SEGS as f64);
        let mut ys = [0.0_f64; PLATE_LUT_LEN];
        let mut ms = [0.0_f64; PLATE_LUT_LEN];
        for i in 0..PLATE_LUT_LEN {
            let x = PLATE_LUT_MIN + (i as f64) * DX;
            ys[i] = if i == PLATE_LUT_SEGS / 2 {
                0.0
            } else {
                plate_exact(x, z)
            };
            let deriv = (plate_exact(x + 1e-6, z) - plate_exact(x - 1e-6, z)) / 2e-6;
            ms[i] = deriv * DX;
        }
        (ys, ms)
    })
}

#[inline(always)]
fn plate_eval(v_g: f64, z: PlateZeroOffsets) -> f64 {
    if (PLATE_LUT_MIN..PLATE_LUT_MAX).contains(&v_g) {
        let pos = (v_g - PLATE_LUT_MIN) * 32.0;
        let idx = (pos as usize).min(PLATE_LUT_SEGS - 1);
        let t = pos - idx as f64;
        let t2 = t * t;
        let t3 = t2 * t;
        let (ys, ms) = init_plate_lut(z);
        (2.0 * t3 - 3.0 * t2 + 1.0) * ys[idx]
            + (t3 - 2.0 * t2 + t) * ms[idx]
            + (-2.0 * t3 + 3.0 * t2) * ys[idx + 1]
            + (t3 - t2) * ms[idx + 1]
    } else {
        plate_exact(v_g, z)
    }
}

/// Single-channel D.W. Fearn VT-5 analog stage (zero heap allocations).
#[derive(Debug, Clone)]
pub struct Vt5AnalogStage {
    sample_rate: f64,
    cached_os_fs: f64,
    // Makeup gain restoring passive insertion loss + pre-gain trim
    makeup_lin: f64,
    // 1st-order Air Lift high shelf (TDF2 at oversampled rate)
    air_b0: f64,
    air_b1: f64,
    air_a1: f64,
    air_z1: f64,
    // Stage 1: Dynamic grid-leak 6072A triode
    r_rc: f64,
    inv_1_plus_r_rc: f64,
    grid_d_cut: f64,
    grid_vb: f64,
    plate_z: PlateZeroOffsets,
    // LF pole/zero contour biquad (TDF2 at oversampled rate)
    lf_b0: f64,
    lf_b1: f64,
    lf_b2: f64,
    lf_a1: f64,
    lf_a2: f64,
    lf_z1: f64,
    lf_z2: f64,
    // Stage 2: ZDF nonlinear Jensen output transformer core + 2nd-order HPF
    k_trap: f64,
    a_c: f64,
    inv_ka: f64,
    c_lin: f64,
    a_lin: f64,
    inv_a_lin: f64,
    core_phi: f64,
    core_s_phi: f64,
    core_s_vc: f64,
    // Host-rate ultra-low protective DC blocker
    dc_s: f64,
    g_dc: f64,
    inv_1_plus_g_dc: f64,
    // Cached dB -> linear converters
    cached_in_db: f64,
    cached_in_lin: f64,
    cached_trim_db: f64,
    cached_trim_lin: f64,
}

impl Vt5AnalogStage {
    pub fn new(sample_rate: f64) -> Self {
        let plate_z = PlateZeroOffsets::compute();
        let grid_d_cut = softplus_w(VT5_GRID_Z_CUT, VT5_W_D);
        let _ = init_plate_lut(plate_z);

        let mut stage = Self {
            sample_rate: sample_rate.max(8_000.0),
            cached_os_fs: -1.0,
            makeup_lin: 10.0_f64
                .powf((VT5_PASSIVE_INSERTION_LOSS_DB + VT5_PRE_GAIN_OFFSET_DB) / 20.0),
            air_b0: 1.0,
            air_b1: 0.0,
            air_a1: 0.0,
            air_z1: 0.0,
            r_rc: 0.0,
            inv_1_plus_r_rc: 1.0,
            grid_d_cut,
            grid_vb: 0.0,
            plate_z,
            lf_b0: 1.0,
            lf_b1: 0.0,
            lf_b2: 0.0,
            lf_a1: 0.0,
            lf_a2: 0.0,
            lf_z1: 0.0,
            lf_z2: 0.0,
            k_trap: 1.0,
            a_c: 1.0,
            inv_ka: 1.0,
            c_lin: 1.0,
            a_lin: 1.0,
            inv_a_lin: 1.0,
            core_phi: 0.0,
            core_s_phi: 0.0,
            core_s_vc: 0.0,
            dc_s: 0.0,
            g_dc: 0.0,
            inv_1_plus_g_dc: 1.0,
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
        self.reset();
    }

    pub fn reset(&mut self) {
        self.air_z1 = 0.0;
        self.grid_vb = 0.0;
        self.lf_z1 = 0.0;
        self.lf_z2 = 0.0;
        self.core_phi = 0.0;
        self.core_s_phi = 0.0;
        self.core_s_vc = 0.0;
        self.dc_s = 0.0;
    }

    #[inline(always)]
    fn update_os_coeffs(&mut self, fs: f64) {
        let k = 2.0 * fs;

        // 1. Tustin prewarped 1st-order Air Lift high shelf
        let ka = 10.0_f64.powf(VT5_AIR_GAIN_DB / 20.0);
        let sqrt_ka = ka.sqrt();
        let wa = k * (PI * VT5_AIR_F_HZ.min(0.45 * fs) / fs).tan();
        let wz_air = wa / sqrt_ka;
        let wp_air = wa * sqrt_ka;
        let inv_a0_air = 1.0 / (1.0 + k / wp_air);
        self.air_b0 = (1.0 + k / wz_air) * inv_a0_air;
        self.air_b1 = (1.0 - k / wz_air) * inv_a0_air;
        self.air_a1 = (1.0 - k / wp_air) * inv_a0_air;

        // 2. Dynamic grid-leak RC step ratio
        self.r_rc = (1.0 / fs) / VT5_TAU_SEC;
        self.inv_1_plus_r_rc = 1.0 / (1.0 + self.r_rc);

        // 3. LF pole/zero contour biquad (Tustin bilinear)
        let wz_lf = 2.0 * PI * VT5_LF_FZ_HZ.min(0.45 * fs);
        let wp_lf = 2.0 * PI * VT5_LF_FP_HZ.min(0.45 * fs);
        let a0_lf = k * k + (wp_lf / VT5_LF_QP) * k + wp_lf * wp_lf;
        let inv_a0_lf = 1.0 / a0_lf;
        self.lf_b0 = (k * k + (wz_lf / VT5_LF_QZ) * k + wz_lf * wz_lf) * inv_a0_lf;
        self.lf_b1 = (2.0 * (wz_lf * wz_lf - k * k)) * inv_a0_lf;
        self.lf_b2 = (k * k - (wz_lf / VT5_LF_QZ) * k + wz_lf * wz_lf) * inv_a0_lf;
        self.lf_a1 = (2.0 * (wp_lf * wp_lf - k * k)) * inv_a0_lf;
        self.lf_a2 = (k * k - (wp_lf / VT5_LF_QP) * k + wp_lf * wp_lf) * inv_a0_lf;

        // 4. ZDF Jensen output transformer core + 2nd-order subsonic HPF
        let w0_hp = 2.0 * PI * VT5_HP_F_HZ.min(0.45 * fs);
        let a_l = w0_hp / VT5_HP_Q;
        let a_c = w0_hp * VT5_HP_Q;
        let inv_ka = 1.0 / (k + a_c);
        let c_lin = k * inv_ka;
        self.k_trap = k;
        self.a_c = a_c;
        self.inv_ka = inv_ka;
        self.c_lin = c_lin;
        self.a_lin = c_lin * k + a_l;
        self.inv_a_lin = 1.0 / self.a_lin;

        self.cached_os_fs = fs;
    }

    /// Precomputes oversampled coefficients, input drive, and output trim once per steady-state block.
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

    /// Clean linear input drive (`vt5_input_db`) prior to the passive LCR equalizer
    /// (MixWave VT-5 nonlinearity resides post-EQ).
    #[inline(always)]
    pub fn process_input_cached(&mut self, x: f64) -> f64 {
        sanitize_f64(sanitize_f64(x) * self.cached_in_lin)
    }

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

    /// Post-EQ Air Lift -> Dynamic Grid-Leak 6072A Class-A Triode -> LF Contour ->
    /// ZDF Nonlinear Jensen Output Transformer Core at the precomputed oversampled rate.
    #[inline(always)]
    pub fn process_post_eq_cached(&mut self, x_passive: f64) -> f64 {
        let x_mk = sanitize_f64(x_passive) * self.makeup_lin;

        // 1. Air Lift 1st-order high shelf (TDF2)
        let u = self.air_b0 * x_mk + self.air_z1;
        self.air_z1 = sanitize_f64(self.air_b1 * x_mk - self.air_a1 * u);

        // 2. Stage 1a: Dynamic grid-leak self-biasing 6072A triode (exact-zero quiescence)
        let r_rc = self.r_rc;
        let v_g = if -(u + self.grid_vb) - VT5_V_TH <= VT5_GRID_Z_CUT {
            self.grid_vb = sanitize_f64(self.grid_vb * self.inv_1_plus_r_rc);
            u + self.grid_vb
        } else {
            let vb_old = self.grid_vb;
            let mut vb = vb_old;
            for _ in 0..2 {
                let z = -(u + vb) - VT5_V_TH;
                let (d, sig) = if z <= VT5_GRID_Z_CUT {
                    (0.0, 0.0)
                } else {
                    let t_z = z / VT5_W_D;
                    if t_z > 30.0 {
                        ((z - self.grid_d_cut).max(0.0), 1.0)
                    } else {
                        let e = t_z.exp();
                        let raw_d = VT5_W_D * e.ln_1p();
                        ((raw_d - self.grid_d_cut).max(0.0), e / (1.0 + e))
                    }
                };
                let f_val = vb * (1.0 + r_rc) - r_rc * VT5_K_CHARGE * d - vb_old;
                let df = 1.0 + r_rc + r_rc * VT5_K_CHARGE * sig;
                vb -= f_val / df;
            }
            vb = vb.clamp(0.0, 40.0);
            self.grid_vb = sanitize_f64(vb);
            let v_raw = u + vb;
            let z_end = -v_raw - VT5_V_TH;
            let d_eff = if z_end <= VT5_GRID_Z_CUT {
                0.0
            } else {
                (softplus_w(z_end, VT5_W_D) - self.grid_d_cut).max(0.0)
            };
            v_raw + VT5_K_D * d_eff
        };

        // 3. Stage 1b: 6072A plate transfer curve (384-segment Hermite cubic LUT on [-6, +6])
        let y_tube = plate_eval(v_g, self.plate_z);

        // 4. LF pole/zero contour biquad (TDF2)
        let v_lf = self.lf_b0 * y_tube + self.lf_z1;
        self.lf_z1 = sanitize_f64(self.lf_b1 * y_tube - self.lf_a1 * v_lf + self.lf_z2);
        self.lf_z2 = sanitize_f64(self.lf_b2 * y_tube - self.lf_a2 * v_lf);

        // 5. Stage 2: ZDF nonlinear Jensen output transformer core + 2nd-order coupling HPF
        let rhs = self.c_lin * (v_lf + self.core_s_phi) - self.core_s_vc * self.inv_ka;
        let mut phi = if rhs.abs() * VT5_CORE_W_NORM < 1e-3 * self.a_lin
            && self.core_phi.abs() * VT5_CORE_W_NORM < 1e-3
        {
            rhs * self.inv_a_lin
        } else {
            let mut p = self.core_phi;
            for _ in 0..8 {
                let uf = VT5_CORE_W_NORM * p;
                let (h, dh) = if uf >= 0.0 {
                    let u2 = uf * uf;
                    let mut h_val = VT5_CORE_C3P * u2 * uf;
                    let mut dh_val = 3.0 * VT5_CORE_C3P * u2 * VT5_CORE_W_NORM;
                    if uf > VT5_CORE_UF_TH {
                        let ex = uf - VT5_CORE_UF_TH;
                        h_val += VT5_CORE_C2SP * ex * ex;
                        dh_val += 2.0 * VT5_CORE_C2SP * ex * VT5_CORE_W_NORM;
                    }
                    (h_val, dh_val)
                } else {
                    let ua = -uf;
                    if ua > VT5_CORE_UF_TH {
                        let ex = ua - VT5_CORE_UF_TH;
                        (-VT5_CORE_C2SN * ex * ex, 2.0 * VT5_CORE_C2SN * ex * VT5_CORE_W_NORM)
                    } else {
                        (0.0, 0.0)
                    }
                };
                let err = self.a_lin * p + h - rhs;
                if err.abs() < 1e-12 {
                    break;
                }
                p -= err / (self.a_lin + dh);
            }
            p
        };

        if !phi.is_finite() {
            self.core_phi = 0.0;
            self.core_s_phi = 0.0;
            self.core_s_vc = 0.0;
            return 0.0;
        }
        phi = sanitize_f64(phi);

        let v_out = self.k_trap * phi - self.core_s_phi;
        self.core_s_phi = sanitize_f64(2.0 * self.k_trap * phi - self.core_s_phi);
        let v_c = (self.core_s_vc + self.a_c * (v_lf - v_out)) * self.inv_ka;
        self.core_s_vc = sanitize_f64(2.0 * self.k_trap * v_c - self.core_s_vc);
        self.core_phi = phi;

        sanitize_f64(v_out)
    }

    #[inline(always)]
    pub fn process_post_eq_at_rate(&mut self, x_passive: f64, fs: f64) -> f64 {
        if fs != self.cached_os_fs {
            self.update_os_coeffs(fs);
        }
        self.process_post_eq_cached(x_passive)
    }

    #[inline(always)]
    pub fn process_dc_block_cached(&mut self, y_amp: f64) -> f64 {
        let y_amp = sanitize_f64(y_amp);
        let v_dc = (self.g_dc * y_amp + self.dc_s) * self.inv_1_plus_g_dc;
        self.dc_s = sanitize_f64(2.0 * v_dc - self.dc_s);
        let y_dc = y_amp - v_dc;
        sanitize_f64(y_dc * self.cached_trim_lin)
    }

    /// Host-rate protective DC blocker and output trim.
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

    struct Vt5FullTone {
        gain_db: f64,
        thd_pct: f64,
        h_dbc: [f64; 7],
    }

    fn measure_vt5_tone_full(
        f0: f64,
        level_dbfs: f64,
        eq: &Vt5EqSettings,
        input_db: f64,
    ) -> Vt5FullTone {
        let sr = 48_000.0;
        let mut dsp = Vt5ChannelDsp::new(sr);
        let amp = 10.0_f64.powf(level_dbfs / 20.0);
        let settle = 48_000usize;
        let n_fft = 48_000usize;

        let mut re = [0.0_f64; 7];
        let mut im = [0.0_f64; 7];
        for n in 0..(settle + n_fft) {
            let x = amp * (2.0 * PI * f0 * n as f64 / sr).sin();
            let y = dsp.process_simple(x, Oversampling::X2, true, eq, input_db, 0.0);
            assert!(y.is_finite());
            if n >= settle {
                let k = n - settle;
                for h in 1..=6 {
                    let ang = 2.0 * PI * (f0 * h as f64) * k as f64 / sr;
                    re[h] += y * ang.cos();
                    im[h] += y * ang.sin();
                }
            }
        }
        let mag = |h: usize| -> f64 { 2.0 * re[h].hypot(im[h]) / n_fft as f64 };
        let h1 = mag(1).max(1e-12);
        let hrms = (2..=6).map(|h| mag(h).powi(2)).sum::<f64>().sqrt();
        let mut h_dbc = [0.0_f64; 7];
        for (h, slot) in h_dbc.iter_mut().enumerate().skip(1) {
            *slot = 20.0 * (mag(h) / h1).max(1e-12).log10();
        }
        Vt5FullTone {
            gain_db: 20.0 * (h1 / amp).log10(),
            thd_pct: 100.0 * hrms / h1,
            h_dbc,
        }
    }

    #[test]
    fn vt5_linear_analysis_3hz_to_20khz_test() {
        let flat = Vt5EqSettings::default();
        let targets_m18 = [
            (3.0, -9.419),
            (5.0, -2.263),
            (8.0, 1.058),
            (10.0, 1.490),
            (15.0, 0.816),
            (20.0, 0.145),
            (35.0, -0.205),
            (50.0, -0.133),
            (100.0, -0.013),
            (500.0, 0.099),
            (1_000.0, 0.240),
            (2_000.0, 0.489),
            (5_000.0, 0.725),
            (10_000.0, 0.780),
            (20_000.0, 0.792),
        ];

        println!("=== VT-5 LINEAR ANALYSIS (-18 dBFS) ===");
        for (f, tgt) in targets_m18 {
            let r = measure_vt5_tone_full(f, -18.0, &flat, 0.0);
            let err = r.gain_db - tgt;
            println!("VT5_LIN_-18 {f:7.1} Hz: gain={:+.3} dB (MixWave={tgt:+.3}, err={err:+.3})", r.gain_db);
            assert!(
                err.abs() <= 0.20,
                "VT-5 -18 dBFS linear @ {f} Hz: expected {tgt:+.3} ±0.20 dB, got {:+.3}",
                r.gain_db
            );
        }

        // 0.00 dBFS subsonic core saturation & HF headroom check
        let targets_0db = [
            (5.0, -13.0, -9.0),
            (10.0, -6.0, -4.0),
            (20.0, -2.2, -1.6),
            (45.0, -1.25, -0.80),
            (100.0, -0.80, -0.45),
            (1_000.0, -0.35, -0.15),
            (10_000.0, 0.05, 0.35),
        ];
        println!("=== VT-5 LINEAR ANALYSIS (0 dBFS) ===");
        for (f, lo, hi) in targets_0db {
            let r = measure_vt5_tone_full(f, 0.0, &flat, 0.0);
            println!("VT5_LIN_0DB {f:7.1} Hz: gain={:+.3} dB", r.gain_db);
            assert!(
                (lo..=hi).contains(&r.gain_db),
                "VT-5 0 dBFS @ {f} Hz: expected [{lo:+.2}, {hi:+.2}], got {:+.3}",
                r.gain_db
            );
        }
    }

    #[test]
    fn vt5_harmonic_analysis_multilevel_and_lf_test() {
        let flat = Vt5EqSettings::default();
        println!("=== VT-5 HARMONIC MATRIX (1 kHz, -24..0 dBFS) ===");
        let mut h2_m9 = 0.0;
        let mut h2_m6 = 0.0;
        let mut h3_m6 = 0.0;
        let mut r_1k_0 = None;
        for lvl in [-24.0, -18.0, -12.0, -9.0, -6.0, -3.0, 0.0] {
            let r = measure_vt5_tone_full(1_000.0, lvl, &flat, 0.0);
            println!(
                "VT5_ML 1kHz {lvl:+3.0}dBFS: gain={:+.3} | THD={:.4}% | H2={:+.2} H3={:+.2} H4={:+.2} H5={:+.2} H6={:+.2}",
                r.gain_db, r.thd_pct, r.h_dbc[2], r.h_dbc[3], r.h_dbc[4], r.h_dbc[5], r.h_dbc[6]
            );
            if (lvl - (-9.0)).abs() < 0.1 {
                h2_m9 = r.h_dbc[2];
            } else if (lvl - (-6.0)).abs() < 0.1 {
                h2_m6 = r.h_dbc[2];
                h3_m6 = r.h_dbc[3];
            } else if lvl.abs() < 0.1 {
                r_1k_0 = Some(r);
            }
        }
        assert!(h2_m9 < -63.0, "1 kHz -9 dBFS H2 cancellation dip expected < -63 dBc, got {h2_m9:.2}");
        assert!(h3_m6 > h2_m6 + 5.0, "1 kHz -6 dBFS H3 ({h3_m6:.2}) must overtake H2 ({h2_m6:.2})");

        let r0 = r_1k_0.expect("0 dBFS measurement present");
        assert!((r0.gain_db - (-0.252)).abs() <= 0.08, "1 kHz 0 dBFS gain: {:+.3}", r0.gain_db);
        assert!((r0.h_dbc[2] - (-39.8)).abs() <= 2.5, "1 kHz 0 dBFS H2: {:.2}", r0.h_dbc[2]);
        assert!((r0.h_dbc[3] - (-34.0)).abs() <= 2.5, "1 kHz 0 dBFS H3: {:.2}", r0.h_dbc[3]);
        assert!((r0.h_dbc[4] - (-41.3)).abs() <= 2.5, "1 kHz 0 dBFS H4: {:.2}", r0.h_dbc[4]);

        println!("=== VT-5 LF HAMMERSTEIN GROWTH (0 dBFS) ===");
        let r_185 = measure_vt5_tone_full(185.0, 0.0, &flat, 0.0);
        let r_100 = measure_vt5_tone_full(100.0, 0.0, &flat, 0.0);
        let r_45 = measure_vt5_tone_full(45.0, 0.0, &flat, 0.0);
        for (f, r) in [(45.0, &r_45), (100.0, &r_100), (185.0, &r_185)] {
            println!(
                "VT5_LF {f:5.0}Hz 0dBFS: gain={:+.3} | THD={:.3}% | H2={:+.2} H3={:+.2} H4={:+.2} H5={:+.2}",
                r.gain_db, r.thd_pct, r.h_dbc[2], r.h_dbc[3], r.h_dbc[4], r.h_dbc[5]
            );
        }
        assert!(
            r_45.h_dbc[2] > r_100.h_dbc[2] && r_100.h_dbc[2] > r_185.h_dbc[2] && r_185.h_dbc[2] >= r0.h_dbc[2],
            "H2 must grow monotonically toward LF: 45Hz={:.2}, 100Hz={:.2}, 185Hz={:.2}, 1kHz={:.2}",
            r_45.h_dbc[2], r_100.h_dbc[2], r_185.h_dbc[2], r0.h_dbc[2]
        );
        assert!((r_45.h_dbc[2] - (-26.6)).abs() <= 2.5, "45Hz 0dBFS H2: {:.2}", r_45.h_dbc[2]);
        assert!((r_45.h_dbc[3] - (-28.1)).abs() <= 2.5, "45Hz 0dBFS H3: {:.2}", r_45.h_dbc[3]);
        assert!((r_100.h_dbc[2] - (-33.2)).abs() <= 2.5, "100Hz 0dBFS H2: {:.2}", r_100.h_dbc[2]);
        assert!((r_100.h_dbc[3] - (-31.9)).abs() <= 2.5, "100Hz 0dBFS H3: {:.2}", r_100.h_dbc[3]);
    }

    #[test]
    fn vt5_post_eq_interaction_and_hostile_safety_test() {
        let flat = Vt5EqSettings::default();
        let lb12 = Vt5EqSettings {
            low_boost_freq_hz: 100.0,
            low_boost_db: 12.0,
            ..Default::default()
        };
        let lc12 = Vt5EqSettings {
            low_cut_freq_hz: 100.0,
            low_cut_db: 12.0,
            ..Default::default()
        };

        let r_flat = measure_vt5_tone_full(100.0, -12.0, &flat, 0.0);
        let r_lb12 = measure_vt5_tone_full(100.0, -12.0, &lb12, 0.0);
        let r_in6_flat = measure_vt5_tone_full(100.0, -12.0, &flat, 6.0);
        let r_in6_lc12 = measure_vt5_tone_full(100.0, -12.0, &lc12, 6.0);

        println!(
            "VT5_POST_EQ 100Hz@-12dBFS: Flat THD={:.4}% | LB+12 THD={:.4}% | In+6 THD={:.4}% | In+6+LC-12 THD={:.4}%",
            r_flat.thd_pct, r_lb12.thd_pct, r_in6_flat.thd_pct, r_in6_lc12.thd_pct
        );

        assert!(r_flat.thd_pct < 0.15, "Flat -12 dBFS THD must be < 0.15%, got {:.4}%", r_flat.thd_pct);
        assert!(r_lb12.thd_pct > 1.80, "Post-EQ LB+12 must drive tube (> 1.8%), got {:.4}%", r_lb12.thd_pct);
        assert!(r_in6_flat.thd_pct > 1.00, "In+6 Flat THD must be > 1.0%, got {:.4}%", r_in6_flat.thd_pct);
        assert!(r_in6_lc12.thd_pct < 0.25, "Pre-tube LC-12 must clean up In+6 (< 0.25%), got {:.4}%", r_in6_lc12.thd_pct);

        // +30 dBFS (31.6228 linear) hostile overload + decay hygiene at 10 Hz and 1 kHz
        let amp_30 = 10.0_f64.powf(30.0 / 20.0);
        for f in [10.0, 1_000.0] {
            let mut dsp = Vt5ChannelDsp::new(48_000.0);
            for n in 0..4_800 {
                let x = if n == 0 {
                    amp_30
                } else {
                    amp_30 * (2.0 * PI * f * n as f64 / 48_000.0).sin()
                };
                let y = dsp.process_simple(x, Oversampling::X2, true, &flat, 0.0, 0.0);
                assert!(y.is_finite() && y.abs() < 12.0, "Hostile +30 dBFS @ {f} Hz unbounded/NaN at {n}: {y}");
            }
            // Decay to zero on silence
            let mut last = 0.0;
            for _ in 0..240_000 {
                last = dsp.process_simple(0.0, Oversampling::X2, true, &flat, 0.0, 0.0);
                assert!(last.is_finite());
            }
            assert!(last.abs() < 1e-6, "Tail did not decay on silence after {f} Hz +30 dBFS: {last}");
        }
    }

    #[test]
    fn vt5_overdrive_above_0dbfs_and_post_eq_bloom_test() {
        let flat = Vt5EqSettings::default();
        println!("=== VT-5 ABOVE-0 dBFS OVERDRIVE CURVE (1 kHz) ===");
        let mut r_p2 = None;
        let mut r_p3 = None;
        let mut r_p6 = None;
        for lvl in [2.0, 3.0, 4.0, 6.0, 9.0] {
            let r = measure_vt5_tone_full(1_000.0, lvl, &flat, 0.0);
            let thd_db = 20.0 * (r.thd_pct / 100.0).max(1e-12).log10();
            println!(
                "VT5_OD 1kHz {lvl:+3.0}dBFS: gain={:+.3} | THD={thd_db:+.2} dB ({:.2}%) | H2={:+.2} H3={:+.2} H4={:+.2} H5={:+.2}",
                r.gain_db, r.thd_pct, r.h_dbc[2], r.h_dbc[3], r.h_dbc[4], r.h_dbc[5]
            );
            if (lvl - 2.0).abs() < 0.1 {
                r_p2 = Some((r, thd_db));
            } else if (lvl - 3.0).abs() < 0.1 {
                r_p3 = Some((r, thd_db));
            } else if (lvl - 6.0).abs() < 0.1 {
                r_p6 = Some((r, thd_db));
            }
        }

        let (p2, thd2) = r_p2.expect("+2 dBFS present");
        assert!((p2.gain_db - (-0.783)).abs() <= 0.15, "+2 dBFS gain: {:+.3}", p2.gain_db);
        assert!((thd2 - (-24.31)).abs() <= 2.0, "+2 dBFS THD: {thd2:+.2} dB");
        assert!((p2.h_dbc[2] - (-27.4)).abs() <= 2.5, "+2 dBFS H2: {:+.2}", p2.h_dbc[2]);
        assert!((p2.h_dbc[3] - (-27.7)).abs() <= 2.5, "+2 dBFS H3: {:+.2}", p2.h_dbc[3]);

        let (p3, thd3) = r_p3.expect("+3 dBFS present");
        assert!((p3.gain_db - (-1.368)).abs() <= 0.20, "+3 dBFS gain: {:+.3}", p3.gain_db);
        assert!((thd3 - (-18.48)).abs() <= 1.5, "+3 dBFS THD: {thd3:+.2} dB");
        assert!((p3.h_dbc[2] - (-20.4)).abs() <= 2.0, "+3 dBFS H2: {:+.2}", p3.h_dbc[2]);
        assert!((p3.h_dbc[3] - (-23.1)).abs() <= 2.0, "+3 dBFS H3: {:+.2}", p3.h_dbc[3]);

        let (p6, thd6) = r_p6.expect("+6 dBFS present");
        assert!((p6.gain_db - (-4.170)).abs() <= 0.25, "+6 dBFS gain: {:+.3}", p6.gain_db);
        assert!((thd6 - (-10.57)).abs() <= 1.2, "+6 dBFS THD: {thd6:+.2} dB");
        assert!((p6.h_dbc[2] - (-11.2)).abs() <= 1.5, "+6 dBFS H2: {:+.2}", p6.h_dbc[2]);
        assert!((p6.h_dbc[3] - (-21.0)).abs() <= 2.5, "+6 dBFS H3: {:+.2}", p6.h_dbc[3]);
        assert!((p6.h_dbc[4] - (-24.8)).abs() <= 2.5, "+6 dBFS H4: {:+.2}", p6.h_dbc[4]);

        // Full 5-band Combo B post-EQ bloom at 0 dBFS (1 kHz, 2.2 kHz, 5 kHz)
        let combo_b = Vt5EqSettings {
            low_cut_freq_hz: 30.0,
            low_cut_db: 8.0,
            low_boost_freq_hz: 40.0,
            low_boost_db: 10.0,
            mid_cut_freq_hz: 200.0,
            mid_cut_db: 10.0,
            high_boost_freq_hz: 5_000.0,
            high_boost_db: 10.0,
            hf_q: 0.9,
            high_cut_freq_hz: 10_000.0,
            high_cut_db: 4.0,
        };
        let c1k = measure_vt5_tone_full(1_000.0, 0.0, &combo_b, 0.0);
        let c2k2 = measure_vt5_tone_full(2_200.0, 0.0, &combo_b, 0.0);
        let c5k = measure_vt5_tone_full(5_000.0, 0.0, &combo_b, 0.0);
        let thd_1k = 20.0 * (c1k.thd_pct / 100.0).max(1e-12).log10();
        let thd_2k2 = 20.0 * (c2k2.thd_pct / 100.0).max(1e-12).log10();
        let thd_5k = 20.0 * (c5k.thd_pct / 100.0).max(1e-12).log10();
        println!(
            "VT5_COMBO_B_0DB 1kHz: G={:+.2} THD={thd_1k:+.2} H2={:+.1} H3={:+.1} | 2.2kHz: G={:+.2} THD={thd_2k2:+.2} H2={:+.1} H3={:+.1} | 5kHz: G={:+.2} THD={thd_5k:+.2} H2={:+.1} H3={:+.1}",
            c1k.gain_db, c1k.h_dbc[2], c1k.h_dbc[3],
            c2k2.gain_db, c2k2.h_dbc[2], c2k2.h_dbc[3],
            c5k.gain_db, c5k.h_dbc[2], c5k.h_dbc[3],
        );
        // Combo B at 1 kHz (~+2 dB boost) blooms cleanly vs Flat (-32 dB)
        assert!((thd_1k - (-24.08)).abs() <= 2.5, "Combo B 1 kHz THD: {thd_1k:+.2} dB");
        // No spurious -36 dB G(3) dip at 2.2 kHz (MixWave H3 = -21.7 dBc)
        assert!(c2k2.h_dbc[3] > -25.0, "Combo B 2.2 kHz H3 must not dip (got {:+.2} dBc)", c2k2.h_dbc[3]);
        // Full 5 kHz HF bloom into plate cutoff (MixWave THD = -6.59 dB, H2 = -6.8 dBc)
        assert!((thd_5k - (-6.59)).abs() <= 1.5, "Combo B 5 kHz THD: {thd_5k:+.2} dB");
        assert!((c5k.h_dbc[2] - (-6.8)).abs() <= 2.0, "Combo B 5 kHz H2: {:+.2} dBc", c5k.h_dbc[2]);
    }

    #[test]
    fn vt5_multiband_lc_lb_mc_200hz_interaction_test() {
        let combo_a = Vt5EqSettings {
            low_cut_freq_hz: 30.0,
            low_cut_db: 6.0,
            low_boost_freq_hz: 40.0,
            low_boost_db: 8.0,
            mid_cut_freq_hz: 200.0,
            mid_cut_db: 8.0,
            ..Default::default()
        };
        let targets = [
            (20.0, 6.945),
            (30.0, 6.036),
            (40.0, 5.340),
            (60.0, 3.785),
            (80.0, 2.109),
            (100.0, 0.466),
            (140.0, -2.355),
            (180.0, -3.902),
            (200.0, -4.022),
            (240.0, -3.350),
            (300.0, -1.910),
        ];
        println!("=== VT-5 MULTI-BAND COMBO A (LC30=-6, LB40=+8, MC200=-8 @ -18 dBFS) ===");
        let mut g180 = 0.0;
        let mut g200 = 0.0;
        let mut g240 = 0.0;
        for (f, tgt) in targets {
            let r = measure_vt5_tone_full(f, -18.0, &combo_a, 0.0);
            let err = r.gain_db - tgt;
            println!("VT5_COMBO_A {f:5.0} Hz: gain={:+.3} dB (MixWave={tgt:+.3}, err={err:+.3})", r.gain_db);
            assert!(
                err.abs() <= 0.40,
                "VT-5 Combo A @ {f} Hz: expected {tgt:+.3} ±0.40 dB, got {:+.3}",
                r.gain_db
            );
            if (f - 180.0).abs() < 0.1 {
                g180 = r.gain_db;
            } else if (f - 200.0).abs() < 0.1 {
                g200 = r.gain_db;
            } else if (f - 240.0).abs() < 0.1 {
                g240 = r.gain_db;
            }
        }
        assert!(
            g200 < g180 && g200 < g240,
            "Mid Cut 200 Hz trough must stay locked at 200 Hz (180={g180:+.2}, 200={g200:+.2}, 240={g240:+.2})"
        );
    }

    #[test]
    fn vt5_60hz_fundamental_headroom_no_dip_test() {
        let combo_b = Vt5EqSettings {
            low_cut_freq_hz: 30.0,
            low_cut_db: 8.0,
            low_boost_freq_hz: 40.0,
            low_boost_db: 10.0,
            mid_cut_freq_hz: 200.0,
            mid_cut_db: 10.0,
            high_boost_freq_hz: 5_000.0,
            high_boost_db: 10.0,
            hf_q: 0.9,
            high_cut_freq_hz: 10_000.0,
            high_cut_db: 4.0,
        };
        println!("=== VT-5 60 Hz FUNDAMENTAL HEADROOM (COMBO B @ 0 dBFS) ===");
        let r30 = measure_vt5_tone_full(30.0, 0.0, &combo_b, 0.0);
        let r45 = measure_vt5_tone_full(45.0, 0.0, &combo_b, 0.0);
        let r60 = measure_vt5_tone_full(60.0, 0.0, &combo_b, 0.0);
        let r80 = measure_vt5_tone_full(80.0, 0.0, &combo_b, 0.0);
        let r100 = measure_vt5_tone_full(100.0, 0.0, &combo_b, 0.0);
        for (f, r) in [(30, &r30), (45, &r45), (60, &r60), (80, &r80), (100, &r100)] {
            let thd_db = 20.0 * (r.thd_pct / 100.0).max(1e-12).log10();
            println!(
                "VT5_LF_HEADROOM {f:3} Hz 0dBFS: G={:+.3} dB | THD={thd_db:+.2} dB | H2={:+.1} H3={:+.1}",
                r.gain_db, r.h_dbc[2], r.h_dbc[3]
            );
        }
        // MixWave Combo B @ 60 Hz 0 dBFS is +1.60 dB (no -7.5 dB core notch!)
        assert!(
            (1.20..=2.20).contains(&r60.gain_db),
            "60 Hz fundamental must stay smooth in [+1.20, +2.20] dB, got {:+.3} dB",
            r60.gain_db
        );
        assert!(
            (r60.gain_db - r45.gain_db).abs() < 0.60,
            "No sudden notch between 45 Hz ({:+.2}) and 60 Hz ({:+.2})",
            r45.gain_db,
            r60.gain_db
        );
    }
}

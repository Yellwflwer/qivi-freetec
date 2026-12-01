//! Zero-allocation symmetric linear-phase Kaiser-windowed FIR half-band oversamplers
//! and fixed-capacity delay lines (doubled ring buffers for modulo-free inner loops).

use std::f64::consts::PI;

const KAISER_BETA: f64 = 10.5;
const RING_CAP: usize = 64;

/// Flushes non-finite values and subnormal amplitudes (`< 1e-25`) cleanly to `0.0`.
#[inline(always)]
fn sanitize_sample(v: f64) -> f64 {
    let a = v.abs();
    if (1e-25..f64::INFINITY).contains(&a) {
        v
    } else {
        0.0
    }
}

/// Modified Bessel function of the first kind, order 0 (`I_0(x)`), 25-term series.
/// Called only at initialization time, never in `process()`.
fn bessel_i0(x: f64) -> f64 {
    let half_x = 0.5 * x;
    let mut sum = 1.0;
    let mut term = 1.0;
    for k in 1..=25 {
        let ratio = half_x / k as f64;
        term *= ratio * ratio;
        sum += term;
    }
    sum
}

/// Computes the `M` unique sidelobe coefficients for a symmetric `(4*M - 1)`-tap
/// Kaiser-windowed half-band FIR filter, normalized so `sum(coeffs) == 0.5`.
fn compute_halfband_coeffs<const M: usize>() -> [f64; M] {
    assert!(M > 0 && 2 * M <= RING_CAP);
    let mut coeffs = [0.0_f64; M];
    let i0_beta = bessel_i0(KAISER_BETA);
    let l_plus_1 = (2 * M) as f64;

    let mut sum = 0.0;
    for (k, slot) in coeffs.iter_mut().enumerate() {
        let d = (2 * M - 1) - 2 * k;
        let sign = if ((d - 1) / 2).is_multiple_of(2) {
            1.0
        } else {
            -1.0
        };
        let sinc = sign / (PI * d as f64);
        let arg = (1.0 - (d as f64 / l_plus_1).powi(2)).max(0.0).sqrt();
        let win = bessel_i0(KAISER_BETA * arg) / i0_beta;
        let raw = 2.0 * sinc * win;
        *slot = raw;
        sum += raw;
    }

    let scale = 0.5 / sum;
    for c in &mut coeffs {
        *c *= scale;
    }
    coeffs
}

/// Expands `M` unique half-band sidelobe weights into a contiguous `2 * M` mirrored table
/// (`[c0..c_{M-1}, c_{M-1}..c0]`) so FIR convolution scans linearly in memory.
fn compute_halfband_coeffs_full<const M: usize>() -> [f64; RING_CAP] {
    let coeffs = compute_halfband_coeffs::<M>();
    let mut full = [0.0_f64; RING_CAP];
    for k in 0..M {
        full[k] = coeffs[k];
        full[M + k] = coeffs[M - 1 - k];
    }
    full
}

/// Contiguous 4-way unrolled dot product with 4 independent FMA accumulators for SIMD auto-vectorization.
#[inline(always)]
fn dot_unrolled_4(data: &[f64], taps: &[f64]) -> f64 {
    let mut a0 = 0.0;
    let mut a1 = 0.0;
    let mut a2 = 0.0;
    let mut a3 = 0.0;
    let (d_chunks, d_rem) = data.as_chunks::<4>();
    let (t_chunks, t_rem) = taps.as_chunks::<4>();
    for (d, t) in d_chunks.iter().zip(t_chunks.iter()) {
        a0 += d[0] * t[0];
        a1 += d[1] * t[1];
        a2 += d[2] * t[2];
        a3 += d[3] * t[3];
    }
    let mut sum = (a0 + a1) + (a2 + a3);
    for (&d, &t) in d_rem.iter().zip(t_rem.iter()) {
        sum += d * t;
    }
    sum
}

/// Zero-allocation symmetric linear-phase FIR 2x half-band upsampler.
#[derive(Debug, Clone)]
pub struct FirHalfBandUpsampler<const M: usize> {
    buf: [f64; RING_CAP * 2],
    pos: usize,
    coeffs_full: [f64; RING_CAP],
}

impl<const M: usize> Default for FirHalfBandUpsampler<M> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const M: usize> FirHalfBandUpsampler<M> {
    pub fn new() -> Self {
        Self {
            buf: [0.0; RING_CAP * 2],
            pos: 0,
            coeffs_full: compute_halfband_coeffs_full::<M>(),
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        self.buf = [0.0; RING_CAP * 2];
        self.pos = 0;
    }

    #[inline(always)]
    pub fn upsample(&mut self, x: f64) -> [f64; 2] {
        let len = 2 * M;
        let safe_x = sanitize_sample(x);
        self.buf[self.pos] = safe_x;
        self.buf[self.pos + len] = safe_x;

        let base = self.pos + len;
        let data = &self.buf[self.pos + 1..self.pos + 1 + len];
        let taps = &self.coeffs_full[..len];
        let y0 = dot_unrolled_4(data, taps);

        let y1 = self.buf[base - (M - 1)];

        self.pos += 1;
        if self.pos >= len {
            self.pos = 0;
        }
        [sanitize_sample(y0), y1]
    }
}

/// Zero-allocation symmetric linear-phase FIR 2x half-band downsampler.
#[derive(Debug, Clone)]
pub struct FirHalfBandDownsampler<const M: usize> {
    even_buf: [f64; RING_CAP * 2],
    odd_buf: [f64; RING_CAP * 2],
    even_pos: usize,
    odd_pos: usize,
    coeffs_full: [f64; RING_CAP],
}

impl<const M: usize> Default for FirHalfBandDownsampler<M> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const M: usize> FirHalfBandDownsampler<M> {
    pub fn new() -> Self {
        assert!(M < RING_CAP);
        Self {
            even_buf: [0.0; RING_CAP * 2],
            odd_buf: [0.0; RING_CAP * 2],
            even_pos: 0,
            odd_pos: 0,
            coeffs_full: compute_halfband_coeffs_full::<M>(),
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        self.even_buf = [0.0; RING_CAP * 2];
        self.odd_buf = [0.0; RING_CAP * 2];
        self.even_pos = 0;
        self.odd_pos = 0;
    }

    #[inline(always)]
    pub fn downsample(&mut self, x_even: f64, x_odd: f64) -> f64 {
        let even_len = 2 * M;
        let odd_len = M + 1;

        let safe_even = sanitize_sample(x_even);
        let safe_odd = sanitize_sample(x_odd);
        self.even_buf[self.even_pos] = safe_even;
        self.even_buf[self.even_pos + even_len] = safe_even;
        self.odd_buf[self.odd_pos] = safe_odd;
        self.odd_buf[self.odd_pos + odd_len] = safe_odd;

        let data = &self.even_buf[self.even_pos + 1..self.even_pos + 1 + even_len];
        let taps = &self.coeffs_full[..even_len];
        let fir_even = dot_unrolled_4(data, taps);

        // `odd_len = M + 1`, so `(odd_pos + odd_len - M) == (odd_pos + 1)`.
        let center_odd = self.odd_buf[self.odd_pos + 1];

        self.even_pos += 1;
        if self.even_pos >= even_len {
            self.even_pos = 0;
        }
        self.odd_pos += 1;
        if self.odd_pos >= odd_len {
            self.odd_pos = 0;
        }

        sanitize_sample(0.5 * (center_odd + fir_even))
    }
}

/// Complete 2x linear-phase FIR half-band oversampler (`N = 4*M - 1` taps).
#[derive(Debug, Clone)]
pub struct Oversampler2x<const M: usize = 24> {
    pub up: FirHalfBandUpsampler<M>,
    pub down: FirHalfBandDownsampler<M>,
}

impl<const M: usize> Default for Oversampler2x<M> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const M: usize> Oversampler2x<M> {
    /// Exact round-trip integer host-sample latency for `upsample -> downsample`.
    pub const LATENCY_SAMPLES: usize = 2 * M - 1;

    pub fn new() -> Self {
        Self {
            up: FirHalfBandUpsampler::new(),
            down: FirHalfBandDownsampler::new(),
        }
    }

    #[inline(always)]
    pub fn upsample(&mut self, x: f64) -> [f64; 2] {
        self.up.upsample(x)
    }

    #[inline(always)]
    pub fn downsample(&mut self, x_even: f64, x_odd: f64) -> f64 {
        self.down.downsample(x_even, x_odd)
    }

    #[inline]
    pub fn reset(&mut self) {
        self.up.reset();
        self.down.reset();
    }
}

/// Fixed-capacity integer sample delay line (zero heap allocation).
#[derive(Debug, Clone)]
pub struct DelayLine<const CAP: usize> {
    buf: [f64; CAP],
    pos: usize,
}

impl<const CAP: usize> Default for DelayLine<CAP> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAP: usize> DelayLine<CAP> {
    pub fn new() -> Self {
        assert!(CAP > 0 && CAP.is_power_of_two());
        Self {
            buf: [0.0; CAP],
            pos: 0,
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        self.buf = [0.0; CAP];
        self.pos = 0;
    }

    #[inline(always)]
    pub fn process(&mut self, x: f64, delay_samples: usize) -> f64 {
        let mask = CAP - 1;
        let d = delay_samples.min(mask);
        self.buf[self.pos] = sanitize_sample(x);
        let read_idx = self.pos.wrapping_sub(d) & mask;
        let y = self.buf[read_idx];
        self.pos = (self.pos + 1) & mask;
        y
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oversampler_2x_exact_impulse_latency_and_linear_phase() {
        let mut os = Oversampler2x::<24>::new();
        let mut out = [0.0_f64; 96];
        for (i, slot) in out.iter_mut().enumerate() {
            let x = if i == 0 { 1.0 } else { 0.0 };
            let [u0, u1] = os.upsample(x);
            *slot = os.downsample(u0, u1);
        }

        let lat = Oversampler2x::<24>::LATENCY_SAMPLES;
        assert_eq!(lat, 47);
        assert!(
            out[lat] > 0.96 && out[lat] <= 1.0,
            "Impulse peak at latency {lat} should be ~0.976, got {}",
            out[lat]
        );
        let dc_sum: f64 = out.iter().sum();
        assert!(
            (dc_sum - 1.0).abs() < 1e-6,
            "Impulse DC sum should be 1.0, got {dc_sum}"
        );

        for offset in 1..=20 {
            let pre = out[lat - offset];
            let post = out[lat + offset];
            assert!(
                (pre - post).abs() < 1e-12,
                "Asymmetry at offset {offset}: pre={pre}, post={post}"
            );
        }
    }

    #[test]
    fn oversampler_2x_passband_flat_and_stopband_gt_100db() {
        let fs = 48_000.0;
        for &f in &[20.0, 1_000.0, 16_000.0, 20_000.0] {
            let mut os = Oversampler2x::<24>::new();
            let settle = 1_024;
            let meas = 4_800;
            let mut in_sq = 0.0;
            let mut out_sq = 0.0;
            for n in 0..(settle + meas) {
                let x = (2.0 * PI * f * n as f64 / fs).sin();
                let [u0, u1] = os.upsample(x);
                let y = os.downsample(u0, u1);
                if n >= settle {
                    in_sq += x * x;
                    out_sq += y * y;
                }
            }
            let db = 20.0 * (out_sq / in_sq).sqrt().log10();
            assert!(
                db.abs() < 0.02,
                "Passband at {f} Hz should be flat within ±0.02 dB, got {db:+.4} dB"
            );
        }

        let mut down = FirHalfBandDownsampler::<24>::new();
        let fs_2x = 96_000.0;
        let f_stop = 32_000.0;
        let settle = 1_024;
        let meas = 4_096;
        let mut out_sq = 0.0;
        for n in 0..(settle + meas) {
            let x_even = (2.0 * PI * f_stop * (2 * n) as f64 / fs_2x).sin();
            let x_odd = (2.0 * PI * f_stop * (2 * n + 1) as f64 / fs_2x).sin();
            let y = down.downsample(x_even, x_odd);
            if n >= settle {
                out_sq += y * y;
            }
        }
        let rms_out = (out_sq / meas as f64).sqrt();
        let rms_in = std::f64::consts::FRAC_1_SQRT_2;
        let rej_db = 20.0 * (rms_out / rms_in).log10();
        assert!(
            rej_db < -100.0,
            "Stopband rejection at 32 kHz must exceed 100 dB, got {rej_db:.2} dB"
        );
    }

    #[test]
    fn oversampler_4x_exact_impulse_latency_59() {
        let mut os2 = Oversampler2x::<24>::new();
        let mut os4 = Oversampler2x::<12>::new();
        let mut align_z1 = 0.0;

        let mut out = [0.0_f64; 128];
        for (i, slot) in out.iter_mut().enumerate() {
            let x = if i == 0 { 1.0 } else { 0.0 };
            let [u0, u1] = os2.upsample(x);

            let [u00, u01] = os4.upsample(u0);
            let z0 = os4.downsample(u00, u01);

            let [u10, u11] = os4.upsample(u1);
            let z1 = os4.downsample(u10, u11);

            let d0 = align_z1;
            let d1 = z0;
            align_z1 = z1;

            *slot = os2.downsample(d0, d1);
        }

        assert!(
            out[59] > 0.96 && out[59] <= 1.0,
            "4x impulse peak at latency 59 should be ~0.976, got {}",
            out[59]
        );
        let dc_sum: f64 = out.iter().sum();
        assert!(
            (dc_sum - 1.0).abs() < 1e-5,
            "4x impulse DC sum should be 1.0, got {dc_sum}"
        );
    }
}

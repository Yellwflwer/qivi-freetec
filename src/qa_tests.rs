use super::*;
use nih_plug_egui::EguiState;
use std::cell::Cell;
use std::f64::consts::PI;
use std::time::Instant;

struct MockInitContext {
    latency: Cell<u32>,
}

impl MockInitContext {
    fn new() -> Self {
        Self {
            latency: Cell::new(0),
        }
    }
}

impl InitContext<PultecEqp1a> for MockInitContext {
    fn plugin_api(&self) -> PluginApi {
        PluginApi::Vst3
    }

    fn execute(&self, _task: ()) {}

    fn set_latency_samples(&self, samples: u32) {
        self.latency.set(samples);
    }

    fn set_current_voice_capacity(&self, _capacity: u32) {}
}

struct MockProcessContext;

impl ProcessContext<PultecEqp1a> for MockProcessContext {
    fn plugin_api(&self) -> PluginApi {
        PluginApi::Vst3
    }

    fn execute_background(&self, _task: ()) {}

    fn execute_gui(&self, _task: ()) {}

    fn transport(&self) -> &Transport {
        unreachable!("PultecEqp1a::process does not access transport")
    }

    fn next_event(&mut self) -> Option<PluginNoteEvent<PultecEqp1a>> {
        None
    }

    fn send_event(&mut self, _event: PluginNoteEvent<PultecEqp1a>) {}

    fn set_latency_samples(&self, _samples: u32) {}

    fn set_current_voice_capacity(&self, _capacity: u32) {}
}

#[allow(clippy::too_many_arguments)]
fn build_params(
    low_freq: LowFreq,
    low_boost: f32,
    low_atten: f32,
    high_freq: HighFreq,
    high_boost: f32,
    bandwidth: f32,
    high_atten: f32,
    high_atten_freq: HighAttenFreq,
    eq_in: bool,
    power: bool,
    os: Oversampling,
    output_trim: f32,
) -> Arc<PultecParams> {
    let p = PultecParams {
        editor_state: EguiState::from_size(900, 390),
        low_freq: EnumParam::new("Low Freq", low_freq),
        low_boost: FloatParam::new(
            "Low Boost",
            low_boost,
            FloatRange::Linear {
                min: 0.0,
                max: 10.0,
            },
        )
        .with_smoother(SmoothingStyle::Linear(5.0)),
        low_atten: FloatParam::new(
            "Low Atten",
            low_atten,
            FloatRange::Linear {
                min: 0.0,
                max: 10.0,
            },
        )
        .with_smoother(SmoothingStyle::Linear(5.0)),
        high_freq: EnumParam::new("High Freq", high_freq),
        high_boost: FloatParam::new(
            "High Boost",
            high_boost,
            FloatRange::Linear {
                min: 0.0,
                max: 10.0,
            },
        )
        .with_smoother(SmoothingStyle::Linear(5.0)),
        bandwidth: FloatParam::new(
            "Bandwidth",
            bandwidth,
            FloatRange::Linear {
                min: 0.0,
                max: 10.0,
            },
        )
        .with_smoother(SmoothingStyle::Linear(5.0)),
        high_atten: FloatParam::new(
            "High Atten",
            high_atten,
            FloatRange::Linear {
                min: 0.0,
                max: 10.0,
            },
        )
        .with_smoother(SmoothingStyle::Linear(5.0)),
        high_atten_freq: EnumParam::new("High Atten Freq", high_atten_freq),
        eq_in: BoolParam::new("EQ In", eq_in),
        power: BoolParam::new("Power", power),
        oversampling: EnumParam::new("Oversampling", os),
        output_trim: FloatParam::new(
            "Output Trim",
            output_trim,
            FloatRange::Linear {
                min: -12.0,
                max: 12.0,
            },
        )
        .with_smoother(SmoothingStyle::Linear(5.0)),
        ..PultecParams::default()
    };

    p.low_boost.smoothed.reset(low_boost);
    p.low_atten.smoothed.reset(low_atten);
    p.high_boost.smoothed.reset(high_boost);
    p.bandwidth.smoothed.reset(bandwidth);
    p.high_atten.smoothed.reset(high_atten);
    p.output_trim.smoothed.reset(output_trim);
    p.vt5_input_db.smoothed.reset(0.0);
    p.vt5_low_boost.smoothed.reset(0.0);
    p.vt5_low_cut.smoothed.reset(0.0);
    p.vt5_mid_cut.smoothed.reset(0.0);
    p.vt5_high_boost.smoothed.reset(0.0);
    p.vt5_hf_q.smoothed.reset(0.6);
    p.vt5_high_cut.smoothed.reset(0.0);
    Arc::new(p)
}

fn active_qa_params(os: Oversampling) -> Arc<PultecParams> {
    build_params(
        LowFreq::Hz60,
        5.0,
        4.0,
        HighFreq::Khz8,
        6.0,
        6.0,
        4.0,
        HighAttenFreq::Khz10,
        true,
        true,
        os,
        0.0,
    )
}

fn init_plugin(plugin: &mut PultecEqp1a, sample_rate: f32, num_channels: u32) -> u32 {
    let ch = NonZeroU32::new(num_channels).unwrap();
    let layout = AudioIOLayout {
        main_input_channels: Some(ch),
        main_output_channels: Some(ch),
        ..AudioIOLayout::const_default()
    };
    let cfg = BufferConfig {
        sample_rate,
        min_buffer_size: Some(0),
        max_buffer_size: 4096,
        process_mode: ProcessMode::Realtime,
    };
    let mut ctx = MockInitContext::new();
    assert!(plugin.initialize(&layout, &cfg, &mut ctx));
    ctx.latency.get()
}

fn process_block(plugin: &mut PultecEqp1a, channels: &mut [Vec<f32>]) {
    let num_samples = channels.first().map_or(0, Vec::len);
    let mut buffer = Buffer::default();
    unsafe {
        buffer.set_slices(num_samples, |slices| {
            slices.clear();
            for ch in channels.iter_mut() {
                // SAFETY: caller owns `channels` for the duration of `process()` and does not alias.
                let ptr = ch.as_mut_ptr();
                slices.push(std::slice::from_raw_parts_mut(ptr, ch.len()));
            }
        });
    }
    let mut aux = AuxiliaryBuffers {
        inputs: &mut [],
        outputs: &mut [],
    };
    let mut ctx = MockProcessContext;
    let status = plugin.process(&mut buffer, &mut aux, &mut ctx);
    assert!(matches!(status, ProcessStatus::Normal));
}

#[test]
fn qa_1_multi_sample_rate_and_variable_buffer_torture() {
    let rates = [44_100.0_f32, 48_000.0, 88_200.0, 96_000.0, 176_400.0, 192_000.0];
    let fixed_sizes = [0usize, 1, 2, 7, 13, 37, 64, 127, 256, 513, 1024, 4096];
    let amp = 10.0_f64.powf(-12.0 / 20.0);

    for &sr in &rates {
        for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
            let mut plugin = PultecEqp1a {
                params: active_qa_params(os),
                ..Default::default()
            };
            let lat = init_plugin(&mut plugin, sr, 2);
            assert_eq!(lat, 59, "Expected fixed latency 59 at {sr} Hz {os:?}");

            let mut rng = 0x1234_5678_9ABC_DEF1_u64;
            let mut block_sizes: Vec<usize> = fixed_sizes.to_vec();
            for _ in 0..20 {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                block_sizes.push(((rng as usize) % 512) + 1);
            }

            let mut sample_idx = 0usize;
            let mut prev_out = [0.0_f32; 2];

            for bsize in block_sizes {
                let mut chs = vec![vec![0.0_f32; bsize]; 2];
                for i in 0..bsize {
                    let s = (amp
                        * (2.0 * PI * 440.0 * (sample_idx + i) as f64 / sr as f64).sin())
                        as f32;
                    chs[0][i] = s;
                    chs[1][i] = s;
                }
                process_block(&mut plugin, &mut chs);
                for (i, (&y0, &y1)) in chs[0].iter().zip(chs[1].iter()).enumerate() {
                    for (c, y) in [(0usize, y0), (1usize, y1)] {
                        assert!(
                            y.is_finite() && y.abs() < 16.0,
                            "Non-finite or unbounded sample at sr={sr}, os={os:?}, n={}: {y}",
                            sample_idx + i
                        );
                        if sample_idx + i > 128 {
                            let d = (y - prev_out[c]).abs();
                            assert!(
                                d < 0.15,
                                "Click at sr={sr}, os={os:?}, ch={c}, n={}: delta={d:.5}",
                                sample_idx + i
                            );
                        }
                        prev_out[c] = y;
                    }
                }
                sample_idx += bsize;
            }
        }
    }

    // Mid-session initialize() sample-rate switches on the same plugin instance: 48k -> 96k -> 44.1k.
    let mut plugin = PultecEqp1a {
        params: active_qa_params(Oversampling::X2),
        ..Default::default()
    };
    for &sr in &[48_000.0_f32, 96_000.0, 44_100.0] {
        assert_eq!(init_plugin(&mut plugin, sr, 2), 59);
        let mut chs = vec![vec![0.0_f32; 1024]; 2];
        for i in 0..1024 {
            let s = (amp * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).sin()) as f32;
            chs[0][i] = s;
            chs[1][i] = s;
        }
        process_block(&mut plugin, &mut chs);
        for (i, &y) in chs[0].iter().enumerate() {
            assert!(
                y.is_finite() && y.abs() < 16.0,
                "Rate-switch failure at sr={sr} sample {i}: {y}"
            );
        }
        let rms = (chs[0][256..].iter().map(|&v| (v as f64).powi(2)).sum::<f64>()
            / (1024 - 256) as f64)
            .sqrt();
        assert!(rms > 0.05 && rms < 1.0, "Unexpected RMS after switch to {sr}: {rms}");
    }
}

#[test]
fn qa_2_hostile_signal_and_recovery_safety() {
    let sr = 48_000.0_f32;
    let sine_amp = 10.0_f64.powf(-12.0 / 20.0);

    // Measure clean reference -12 dBFS 1 kHz RMS with the exact active EQ settings.
    let mut ref_plugin = PultecEqp1a {
        params: active_qa_params(Oversampling::X2),
        ..Default::default()
    };
    init_plugin(&mut ref_plugin, sr, 2);
    let mut ref_buf = vec![vec![0.0_f32; 4800]; 2];
    for i in 0..4800 {
        let s = (sine_amp * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).sin()) as f32;
        ref_buf[0][i] = s;
        ref_buf[1][i] = s;
    }
    process_block(&mut ref_plugin, &mut ref_buf);
    let ref_rms = (ref_buf[0][2400..4800]
        .iter()
        .map(|&v| (v as f64).powi(2))
        .sum::<f64>()
        / 2400.0)
        .sqrt();
    let ref_db = 20.0 * ref_rms.log10();

    // 2a: Inject NaN, +Inf, -Inf, subnormals, and +30 dBFS spikes, then check < 50 ms recovery.
    let mut plugin = PultecEqp1a {
        params: active_qa_params(Oversampling::X2),
        ..Default::default()
    };
    init_plugin(&mut plugin, sr, 2);

    let hostile = [
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
        1e-38_f32,
        -1e-38_f32,
        31.6_f32,  // +30 dBFS
        -31.6_f32, // -30 dBFS negative spike
        f32::NAN,
    ];
    let mut hostile_buf = vec![vec![0.0_f32; 128]; 2];
    for (idx, &val) in hostile.iter().enumerate() {
        hostile_buf[0][idx * 8] = val;
        hostile_buf[1][idx * 8] = -val;
    }
    process_block(&mut plugin, &mut hostile_buf);
    for ch in &hostile_buf {
        for &y in ch {
            assert!(
                y.is_finite() && y.abs() < 16.0,
                "Hostile input leaked non-finite or explosive output: {y}"
            );
        }
    }

    let mut recover_buf = vec![vec![0.0_f32; 4800]; 2];
    for i in 0..4800 {
        let s = (sine_amp * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).sin()) as f32;
        recover_buf[0][i] = s;
        recover_buf[1][i] = s;
    }
    process_block(&mut plugin, &mut recover_buf);
    for ch in &recover_buf {
        for &y in ch {
            assert!(y.is_finite() && y.abs() < 16.0);
        }
    }
    let rec_rms = (recover_buf[0][2400..4800]
        .iter()
        .map(|&v| (v as f64).powi(2))
        .sum::<f64>()
        / 2400.0)
        .sqrt();
    let rec_db = 20.0 * rec_rms.log10();
    assert!(
        (rec_db - ref_db).abs() < 0.5,
        "Expected clean recovery within < 50 ms: got {rec_db:+.2} dB vs ref {ref_db:+.2} dB"
    );

    // 2b: Sustained +1.0 DC offset for 2.0 seconds -> attenuated cleanly, followed by clean 1 kHz sine.
    let mut dc_plugin = PultecEqp1a {
        params: active_qa_params(Oversampling::X2),
        ..Default::default()
    };
    init_plugin(&mut dc_plugin, sr, 2);
    let mut dc_buf = vec![vec![1.0_f32; 96_000]; 2];
    process_block(&mut dc_plugin, &mut dc_buf);
    for ch in &dc_buf {
        for &y in ch {
            assert!(y.is_finite() && y.abs() < 16.0);
        }
    }
    let tail_dc_peak = dc_buf[0][96_000 - 256..]
        .iter()
        .fold(0.0_f32, |m, &v| m.max(v.abs()));
    assert!(
        tail_dc_peak < 0.01,
        "DC blocker failed to attenuate sustained +1.0 DC below -40 dB, tail peak={tail_dc_peak}"
    );

    let mut post_dc = vec![vec![0.0_f32; 2400]; 2];
    for i in 0..2400 {
        let s = (sine_amp * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).sin()) as f32;
        post_dc[0][i] = s;
        post_dc[1][i] = s;
    }
    process_block(&mut dc_plugin, &mut post_dc);
    for &y in &post_dc[0] {
        assert!(y.is_finite() && y.abs() < 16.0);
    }
    // Extract 1 kHz tone amplitude via Goertzel over 25..50 ms (1200..2400) while 0.95 Hz DC step relaxes.
    let mut re = 0.0_f64;
    let mut im = 0.0_f64;
    for (k, &y) in post_dc[0][1200..2400].iter().enumerate() {
        let ang = 2.0 * PI * 1_000.0 * k as f64 / sr as f64;
        re += y as f64 * ang.cos();
        im += y as f64 * ang.sin();
    }
    let tone_rms = (2.0 * re.hypot(im) / 1200.0) * std::f64::consts::FRAC_1_SQRT_2;
    let tone_db = 20.0 * tone_rms.log10();
    assert!(
        (tone_db - ref_db).abs() < 0.5,
        "Post-DC 1 kHz recovery mismatch within 50 ms: {tone_db:+.2} dB vs ref {ref_db:+.2} dB"
    );
}

#[test]
fn qa_3_steady_state_fast_path_vs_sample_accurate_equivalence() {
    let sr = 48_000.0_f32;
    let params = active_qa_params(Oversampling::X2);

    let mut plugin_fast = PultecEqp1a {
        params: params.clone(),
        ..Default::default()
    };
    init_plugin(&mut plugin_fast, sr, 2);

    let mut plugin_frame = PultecEqp1a {
        params,
        ..Default::default()
    };
    init_plugin(&mut plugin_frame, sr, 2);

    let total = 4096usize;
    let mut fast_l = vec![0.0_f32; total];
    let mut fast_r = vec![0.0_f32; total];
    let mut frame_l = vec![0.0_f32; total];
    let mut frame_r = vec![0.0_f32; total];

    let settings = PassiveEqSettings {
        low_freq_hz: LowFreq::Hz60.freq_hz(),
        low_boost: 5.0,
        low_atten: 4.0,
        high_freq_hz: HighFreq::Khz8.freq_hz(),
        high_boost: 6.0,
        bandwidth: 6.0,
        high_atten: 4.0,
        high_atten_freq_hz: HighAttenFreq::Khz10.freq_hz(),
    };
    let silence_limit = sr as usize;
    let jewel_decay = plugin_frame.jewel_decay;

    // Input audio: stereo multi-tone
    let mut in_l = vec![0.0_f32; total];
    let mut in_r = vec![0.0_f32; total];
    for n in 0..total {
        let t = n as f64 / sr as f64;
        in_l[n] = (0.12 * (2.0 * PI * 110.0 * t).sin() + 0.08 * (2.0 * PI * 3_500.0 * t).sin()) as f32;
        in_r[n] = (0.10 * (2.0 * PI * 220.0 * t).sin() + 0.07 * (2.0 * PI * 6_000.0 * t).sin()) as f32;
    }

    // Fast path runs channel-by-channel (all L dither draws then all R dither draws), while process_frame
    // draws L, R per frame; both use ~2.0e-8 TPDF dither -> deterministic equivalence within 1e-6.
    for start in (0..total).step_by(256) {
        let mut blk = vec![
            in_l[start..start + 256].to_vec(),
            in_r[start..start + 256].to_vec(),
        ];
        process_block(&mut plugin_fast, &mut blk);
        fast_l[start..start + 256].copy_from_slice(&blk[0]);
        fast_r[start..start + 256].copy_from_slice(&blk[1]);
    }

    for n in 0..total {
        let out = plugin_frame.process_frame(
            [in_l[n] as f64, in_r[n] as f64],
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
        frame_l[n] = out[0];
        frame_r[n] = out[1];
    }

    let mut max_diff = 0.0_f32;
    for n in 0..total {
        max_diff = max_diff
            .max((fast_l[n] - frame_l[n]).abs())
            .max((fast_r[n] - frame_r[n]).abs());
    }
    assert!(
        max_diff < 1e-6,
        "Steady-state fast path diverged from sample-accurate process_frame: max_diff={max_diff:.3e}"
    );

    // Block-boundary smooth transition: steady-state (LB=2) -> smoother ramp (LB=2 -> 8) -> steady-state (LB=8).
    let mut trans_plugin = PultecEqp1a::default();
    let p_steady1 = build_params(
        LowFreq::Hz60,
        2.0,
        2.0,
        HighFreq::Khz8,
        3.0,
        5.0,
        1.0,
        HighAttenFreq::Khz10,
        true,
        true,
        Oversampling::X2,
        0.0,
    );
    trans_plugin.params = p_steady1;
    init_plugin(&mut trans_plugin, sr, 2);

    let amp = 10.0_f64.powf(-12.0 / 20.0);
    let mut prev = 0.0_f32;
    let mut idx = 0usize;

    let run_checked_blocks = |plg: &mut PultecEqp1a, blocks: usize, idx: &mut usize, prev: &mut f32| {
        for _ in 0..blocks {
            let mut blk = vec![vec![0.0_f32; 128]; 2];
            for i in 0..128 {
                let s = (amp * (2.0 * PI * 440.0 * (*idx + i) as f64 / sr as f64).sin()) as f32;
                blk[0][i] = s;
                blk[1][i] = s;
            }
            process_block(plg, &mut blk);
            for (i, &y) in blk[0].iter().enumerate() {
                assert!(y.is_finite());
                if *idx + i > 128 {
                    let d = (y - *prev).abs();
                    assert!(d < 0.12, "Block-boundary click at n={}: delta={d:.5}", *idx + i);
                }
                *prev = y;
            }
            *idx += 128;
        }
    };

    run_checked_blocks(&mut trans_plugin, 8, &mut idx, &mut prev);

    let p_ramp = build_params(
        LowFreq::Hz60,
        8.0,
        2.0,
        HighFreq::Khz8,
        3.0,
        5.0,
        1.0,
        HighAttenFreq::Khz10,
        true,
        true,
        Oversampling::X2,
        0.0,
    );
    p_ramp.low_boost.smoothed.reset(2.0);
    p_ramp.low_boost.smoothed.set_target(sr, 8.0);
    assert!(p_ramp.low_boost.smoothed.is_smoothing());
    trans_plugin.params = p_ramp;

    run_checked_blocks(&mut trans_plugin, 12, &mut idx, &mut prev);
    assert!(!trans_plugin.params.low_boost.smoothed.is_smoothing());
}

#[test]
fn qa_4_mono_stereo_layouts_and_lr_channel_isolation() {
    let sr = 48_000.0_f32;
    let amp_m6 = 10.0_f64.powf(-6.0 / 20.0);

    // 1. Mono layout across 1x / 2x / 4x with odd buffer sizes.
    for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
        let mut mono = PultecEqp1a {
            params: active_qa_params(os),
            ..Default::default()
        };
        assert_eq!(init_plugin(&mut mono, sr, 1), 59);
        let mut phase = 0usize;
        for &bsize in &[64usize, 513, 1024] {
            let mut ch = vec![vec![0.0_f32; bsize]];
            for (i, slot) in ch[0].iter_mut().enumerate() {
                *slot = (amp_m6 * (2.0 * PI * 440.0 * (phase + i) as f64 / sr as f64).sin()) as f32;
            }
            process_block(&mut mono, &mut ch);
            for &y in &ch[0] {
                assert!(y.is_finite() && y.abs() < 16.0);
            }
            phase += bsize;
        }
        let mut tail = vec![vec![0.0_f32; 512]];
        for (i, slot) in tail[0].iter_mut().enumerate() {
            *slot = (amp_m6 * (2.0 * PI * 440.0 * (phase + i) as f64 / sr as f64).sin()) as f32;
        }
        process_block(&mut mono, &mut tail);
        let peak = tail[0].iter().fold(0.0_f32, |m, &v| m.max(v.abs()));
        assert!(peak > 0.2, "Expected strong non-zero mono output for {os:?}, got {peak}");
    }

    // 2. Strict L/R channel isolation (heavy EQ + saturation on Left only -> Right < -140 dBFS = 1e-7).
    let heavy_eq = |os| {
        build_params(
            LowFreq::Hz60,
            7.0,
            5.0,
            HighFreq::Khz8,
            8.0,
            4.0,
            4.0,
            HighAttenFreq::Khz10,
            true,
            true,
            os,
            0.0,
        )
    };

    for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
        let mut iso = PultecEqp1a {
            params: heavy_eq(os),
            ..Default::default()
        };
        init_plugin(&mut iso, sr, 2);

        let mut buf = vec![vec![0.0_f32; 4096], vec![0.0_f32; 4096]];
        for (i, slot) in buf[0].iter_mut().enumerate() {
            *slot = (amp_m6 * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).sin()) as f32;
        }
        process_block(&mut iso, &mut buf);

        let right_peak = buf[1].iter().fold(0.0_f32, |m, &v| m.max(v.abs()));
        assert!(
            right_peak < 1e-7,
            "L->R channel bleed exceeded -140 dBFS for {os:?}: right_peak={right_peak:.3e}"
        );
    }

    // 3. Stereo symmetry: identical L/R audio -> |L - R| < 1e-6.
    let mut sym = PultecEqp1a {
        params: heavy_eq(Oversampling::X2),
        ..Default::default()
    };
    init_plugin(&mut sym, sr, 2);
    let mut sbuf = vec![vec![0.0_f32; 2048]; 2];
    for i in 0..2048 {
        let t = i as f64 / sr as f64;
        let s = (amp_m6 * (0.6 * (2.0 * PI * 90.0 * t).sin() + 0.4 * (2.0 * PI * 5_000.0 * t).sin())) as f32;
        sbuf[0][i] = s;
        sbuf[1][i] = s;
    }
    process_block(&mut sym, &mut sbuf);
    let max_lr_diff = sbuf[0]
        .iter()
        .zip(sbuf[1].iter())
        .fold(0.0_f32, |m, (&l, &r)| m.max((l - r).abs()));
    assert!(
        max_lr_diff < 1e-6,
        "Stereo L/R asymmetry too large: max_diff={max_lr_diff:.3e}"
    );
}

#[test]
fn qa_5_exact_constant_latency_pdc_and_power_bypass_null() {
    let sr = 48_000.0_f32;
    let configs = [
        ("OS=1x", Oversampling::X1, true, true),
        ("OS=2x", Oversampling::X2, true, true),
        ("OS=4x", Oversampling::X4, true, true),
        ("EQ_In=false", Oversampling::X2, false, true),
        ("Power=false", Oversampling::X2, true, false),
    ];

    for (label, os, eq_in, power) in configs {
        let mut p = PultecEqp1a {
            params: build_params(
                LowFreq::Hz60,
                0.0,
                0.0,
                HighFreq::Khz8,
                0.0,
                5.0,
                0.0,
                HighAttenFreq::Khz10,
                eq_in,
                power,
                os,
                0.0,
            ),
            ..Default::default()
        };
        assert_eq!(init_plugin(&mut p, sr, 2), 59, "PDC mismatch for {label}");

        let mut buf = vec![vec![0.0_f32; 160]; 2];
        buf[0][0] = 0.25;
        buf[1][0] = 0.25;
        process_block(&mut p, &mut buf);

        let (peak_idx, peak_val) = buf[0]
            .iter()
            .enumerate()
            .fold((0usize, 0.0_f32), |(bi, bv), (i, &v)| {
                if v.abs() > bv {
                    (i, v.abs())
                } else {
                    (bi, bv)
                }
            });
        assert_eq!(peak_idx, 59, "Impulse peak mismatch for {label} (peak={peak_val})");
    }

    // Power-bypass null test against input delayed by exact 59 samples (< -120 dB residual).
    let mut bypassed = PultecEqp1a {
        params: build_params(
            LowFreq::Hz60,
            7.0,
            5.0,
            HighFreq::Khz8,
            6.0,
            5.0,
            5.0,
            HighAttenFreq::Khz10,
            true,
            false,
            Oversampling::X2,
            6.0,
        ),
        ..Default::default()
    };
    init_plugin(&mut bypassed, sr, 2);

    let len = 2048usize;
    let mut orig = vec![vec![0.0_f32; len]; 2];
    for i in 0..len {
        let t = i as f64 / sr as f64;
        orig[0][i] = (0.3 * (2.0 * PI * 330.0 * t).sin() + 0.15 * (2.0 * PI * 4_400.0 * t).sin()) as f32;
        orig[1][i] = (0.25 * (2.0 * PI * 510.0 * t).sin() + 0.15 * (2.0 * PI * 7_100.0 * t).sin()) as f32;
    }
    let mut out = orig.clone();
    process_block(&mut bypassed, &mut out);

    let mut null_peak = 0.0_f64;
    let mut null_sq = 0.0_f64;
    for ch in 0..2 {
        for n in 59..len {
            let err = (out[ch][n] as f64 - orig[ch][n - 59] as f64).abs();
            null_peak = null_peak.max(err);
            null_sq += err * err;
        }
    }
    let null_rms = (null_sq / (2 * (len - 59)) as f64).sqrt();
    assert!(
        null_peak < 1e-6 && null_rms < 1e-6,
        "Power bypass null failed (< -120 dB): peak={null_peak:.3e}, rms={null_rms:.3e}"
    );

    // reset() wipes all filter/FIR/delay memory cleanly -> zero bleed on fresh bounce sample 0.
    let mut loud = PultecEqp1a {
        params: build_params(
            LowFreq::Hz60,
            10.0,
            0.0,
            HighFreq::Khz8,
            0.0,
            5.0,
            0.0,
            HighAttenFreq::Khz10,
            true,
            true,
            Oversampling::X2,
            0.0,
        ),
        ..Default::default()
    };
    init_plugin(&mut loud, sr, 2);
    let mut bass = vec![vec![0.0_f32; 2048]; 2];
    let amp_m3 = 10.0_f64.powf(-3.0 / 20.0);
    for i in 0..2048 {
        let s = (amp_m3 * (2.0 * PI * 60.0 * i as f64 / sr as f64).sin()) as f32;
        bass[0][i] = s;
        bass[1][i] = s;
    }
    process_block(&mut loud, &mut bass);
    loud.reset();

    let mut silence = vec![vec![0.0_f32; 256]; 2];
    process_block(&mut loud, &mut silence);
    let bleed_peak = silence[0]
        .iter()
        .chain(silence[1].iter())
        .fold(0.0_f32, |m, &v| m.max(v.abs()));
    assert!(
        bleed_peak < 1e-6,
        "Loud bass leaked after reset(): sample0={}, peak={bleed_peak:.3e}",
        silence[0][0]
    );
}

#[test]
fn qa_6_chaos_automation_and_rapid_switching_stress() {
    let sr = 48_000.0_f32;
    let total = 240_000usize; // 5 seconds
    let blk = 256usize;

    let mut plugin = PultecEqp1a {
        params: active_qa_params(Oversampling::X2),
        ..Default::default()
    };
    init_plugin(&mut plugin, sr, 2);

    let mut next_switch = 900usize; // 18.75 ms
    let mut force_mid_os_rev = usize::MAX;
    let mut switch_count = 0usize;
    let mut rng = 0xCAFE_BABE_1234_5679_u64;

    let mut cur_lf = LowFreq::Hz60;
    let mut cur_hf = HighFreq::Khz8;
    let mut cur_haf = HighAttenFreq::Khz10;
    let mut cur_os = Oversampling::X2;
    let mut cur_eq_in = true;
    let mut cur_power = true;

    let mut prev = [0.0_f32; 2];
    let mut max_delta = 0.0_f32;
    let mut max_peak = 0.0_f32;

    for start in (0..total).step_by(blk) {
        let len = (total - start).min(blk);

        let target_lb = 5.0 + 4.5 * ((start as f32 / sr) * 1.1).sin();
        let target_la = 4.5 + 4.0 * ((start as f32 / sr) * 1.3 + 0.7).sin();
        let target_hb = 5.0 + 4.5 * ((start as f32 / sr) * 0.9 + 1.4).sin();
        let target_bw = 5.0 + 5.0 * ((start as f32 / sr) * 0.7 + 2.1).cos();
        let target_ha = 4.0 + 4.0 * ((start as f32 / sr) * 1.5 + 0.3).sin();
        let target_trim = 3.0 * ((start as f32 / sr) * 0.8).sin();

        let do_switch = start >= next_switch || start >= force_mid_os_rev;
        if do_switch {
            // Pull current smoother position so float ramps have zero discontinuity on Arc swap.
            let cur_lb = plugin.params.low_boost.smoothed.next();
            let cur_la = plugin.params.low_atten.smoothed.next();
            let cur_hb = plugin.params.high_boost.smoothed.next();
            let cur_bw = plugin.params.bandwidth.smoothed.next();
            let cur_ha = plugin.params.high_atten.smoothed.next();
            let cur_trim = plugin.params.output_trim.smoothed.next();

            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;

            if start >= force_mid_os_rev {
                // Deliberate mid-fade OS reversal 6 ms into transition.
                cur_os = match cur_os {
                    Oversampling::X4 => Oversampling::X1,
                    Oversampling::X1 => Oversampling::X4,
                    Oversampling::X2 => Oversampling::X4,
                };
                force_mid_os_rev = usize::MAX;
            } else {
                switch_count += 1;
                cur_lf = match (rng % 4) as usize {
                    0 => LowFreq::Hz20,
                    1 => LowFreq::Hz30,
                    2 => LowFreq::Hz60,
                    _ => LowFreq::Hz100,
                };
                cur_hf = match ((rng >> 4) % 7) as usize {
                    0 => HighFreq::Khz3,
                    1 => HighFreq::Khz4,
                    2 => HighFreq::Khz5,
                    3 => HighFreq::Khz8,
                    4 => HighFreq::Khz10,
                    5 => HighFreq::Khz12,
                    _ => HighFreq::Khz16,
                };
                cur_haf = match ((rng >> 8) % 3) as usize {
                    0 => HighAttenFreq::Khz5,
                    1 => HighAttenFreq::Khz10,
                    _ => HighAttenFreq::Khz20,
                };
                let prev_os = cur_os;
                cur_os = match ((rng >> 12) % 3) as usize {
                    0 => Oversampling::X1,
                    1 => Oversampling::X2,
                    _ => Oversampling::X4,
                };
                if cur_os != prev_os && switch_count.is_multiple_of(3) {
                    force_mid_os_rev = start + 288; // ~6 ms mid-fade reversal
                }
                if (rng >> 16).is_multiple_of(4) {
                    cur_eq_in = !cur_eq_in;
                }
                if (rng >> 18).is_multiple_of(7) {
                    cur_power = !cur_power;
                }
                // Schedule next switch in 15..40 ms (720..1920 samples).
                next_switch = start + 720 + ((rng >> 24) as usize % 1200);
            }

            let new_p = build_params(
                cur_lf,
                target_lb,
                target_la,
                cur_hf,
                target_hb,
                cur_bw,
                cur_ha,
                cur_haf,
                cur_eq_in,
                cur_power,
                cur_os,
                target_trim,
            );
            new_p.low_boost.smoothed.reset(cur_lb);
            new_p.low_atten.smoothed.reset(cur_la);
            new_p.high_boost.smoothed.reset(cur_hb);
            new_p.bandwidth.smoothed.reset(cur_bw);
            new_p.high_atten.smoothed.reset(cur_ha);
            new_p.output_trim.smoothed.reset(cur_trim);
            plugin.params = new_p;
        }

        plugin.params.low_boost.smoothed.set_target(sr, target_lb);
        plugin.params.low_atten.smoothed.set_target(sr, target_la);
        plugin.params.high_boost.smoothed.set_target(sr, target_hb);
        plugin.params.bandwidth.smoothed.set_target(sr, target_bw);
        plugin.params.high_atten.smoothed.set_target(sr, target_ha);
        plugin.params.output_trim.smoothed.set_target(sr, target_trim);

        let mut chs = vec![vec![0.0_f32; len]; 2];
        for i in 0..len {
            let t = (start + i) as f64 / sr as f64;
            let s = (0.11 * (2.0 * PI * 55.0 * t).sin()
                + 0.08 * (2.0 * PI * 440.0 * t).sin()
                + 0.04 * (2.0 * PI * 3_500.0 * t).sin()
                + 0.02 * (2.0 * PI * 12_000.0 * t).sin()) as f32;
            chs[0][i] = s;
            chs[1][i] = s;
        }

        process_block(&mut plugin, &mut chs);

        for (i, (&y0, &y1)) in chs[0].iter().zip(chs[1].iter()).enumerate() {
            let n = start + i;
            for (c, y) in [(0usize, y0), (1usize, y1)] {
                assert!(y.is_finite() && y.abs() < 8.0, "Chaos runaway at n={n} ch={c}: {y}");
                max_peak = max_peak.max(y.abs());
                if n > 128 {
                    let d = (y - prev[c]).abs();
                    max_delta = max_delta.max(d);
                    assert!(
                        d < 0.35,
                        "Discontinuity glitch at n={n} ch={c}: delta={d:.4} ({} -> {y})",
                        prev[c]
                    );
                }
                prev[c] = y;
            }
        }
    }

    assert!(switch_count >= 120, "Expected rapid switches across 5s, got {switch_count}");
    println!(
        "CHAOS_QA: switches={switch_count}, max_peak={max_peak:.4}, max_delta={max_delta:.4}"
    );
}

#[test]
fn qa_7_auto_sleep_and_instant_wakeup_transient() {
    let sr = 48_000.0_f32;
    let mut plugin = PultecEqp1a {
        params: build_params(
            LowFreq::Hz60,
            0.0,
            0.0,
            HighFreq::Khz8,
            0.0,
            5.0,
            0.0,
            HighAttenFreq::Khz10,
            true,
            true,
            Oversampling::X2,
            0.0,
        ),
        ..Default::default()
    };
    init_plugin(&mut plugin, sr, 2);

    // Briefly warm, then feed silence until auto-sleep triggers (up to 6 s).
    let mut warm = vec![vec![0.1_f32; 512]; 2];
    process_block(&mut plugin, &mut warm);

    for _ in 0..(6 * 48_000 / 512) {
        let mut silence = vec![vec![0.0_f32; 512]; 2];
        process_block(&mut plugin, &mut silence);
        if plugin.is_sleeping {
            break;
        }
    }
    assert!(plugin.is_sleeping, "Plugin did not enter auto-sleep on silence");

    let mut sleep_check = vec![vec![0.0_f32; 512]; 2];
    process_block(&mut plugin, &mut sleep_check);
    for ch in &sleep_check {
        for &y in ch {
            assert_eq!(y, 0.0_f32, "Sleeping plugin must output exact 0.0_f32");
        }
    }

    // Immediately fire -3 dBFS 1 kHz burst starting at non-zero peak on sample 0.
    let amp = 10.0_f64.powf(-3.0 / 20.0);
    let mut burst = vec![vec![0.0_f32; 2048]; 2];
    for i in 0..2048 {
        let s = (amp * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).cos()) as f32;
        burst[0][i] = s;
        burst[1][i] = s;
    }
    process_block(&mut plugin, &mut burst);

    assert!(!plugin.is_sleeping, "Plugin did not wake up immediately on -3 dBFS burst");
    for ch in &burst {
        for &y in ch {
            assert!(y.is_finite() && y.abs() < 16.0);
        }
    }

    let rms_out = (burst[0][256..2048]
        .iter()
        .map(|&v| (v as f64).powi(2))
        .sum::<f64>()
        / (2048 - 256) as f64)
        .sqrt();
    let out_dbfs = 20.0 * rms_out.log10();
    let expected_dbfs = -3.0 - 3.010299956639812 + crate::dsp::calibration::MAKEUP_GAIN_OFFSET_DB;
    assert!(
        (out_dbfs - expected_dbfs).abs() < 0.25,
        "Wake-up steady-state RMS mismatch: got {out_dbfs:+.2} dBFS, expected {expected_dbfs:+.2} dBFS"
    );
}

#[test]
fn qa_8_realtime_cpu_budget_benchmark() {
    let sr = 48_000.0_f32;
    let total_frames = 480_000usize; // 10 seconds @ 48 kHz
    let block_size = 512usize;
    let blocks = total_frames / block_size;
    let amp = 10.0_f64.powf(-12.0 / 20.0);

    let mut template = vec![vec![0.0_f32; block_size]; 2];
    for i in 0..block_size {
        let s = (amp * (2.0 * PI * 440.0 * i as f64 / sr as f64).sin()) as f32;
        template[0][i] = s;
        template[1][i] = s;
    }

    for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
        let mut plugin = PultecEqp1a {
            params: active_qa_params(os),
            ..Default::default()
        };
        init_plugin(&mut plugin, sr, 2);

        let mut work = template.clone();
        // Warmup 1 block
        process_block(&mut plugin, &mut work);

        let t0 = Instant::now();
        for b in 0..blocks {
            // Refill with non-zero input without extra trig overhead so we benchmark DSP cleanly.
            work[0].copy_from_slice(&template[0]);
            work[1].copy_from_slice(&template[1]);
            // Slight variation prevents branch prediction artifacts without touching allocation.
            work[0][0] += (b as f32) * 1e-7;
            process_block(&mut plugin, &mut work);
        }
        let elapsed = t0.elapsed();
        let ms = elapsed.as_secs_f64() * 1_000.0;
        let pct = (elapsed.as_secs_f64() / (blocks * block_size) as f64 * sr as f64) * 100.0;

        println!("CPU_BENCH {os:?}: elapsed={ms:.2} ms for 10.0s stereo 48kHz -> {pct:.2}% of 1 core");

        #[cfg(not(debug_assertions))]
        if os == Oversampling::X2 {
            assert!(
                pct < 10.0,
                "OS=2x single-core CPU usage too high: {pct:.2}% (limit < 10.0%)"
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_vt5_params(
    os: Oversampling,
    eq_in: bool,
    power: bool,
    lb: f32,
    lc: f32,
    mc: f32,
    hb: f32,
    q: f32,
    hc: f32,
) -> Arc<PultecParams> {
    let p = PultecParams {
        model: EnumParam::new("Model", EqModel::Vt5),
        oversampling: EnumParam::new("Oversampling", os),
        eq_in: BoolParam::new("EQ In", eq_in),
        power: BoolParam::new("Power", power),
        vt5_low_boost: FloatParam::new("VT-5 Low Boost", lb, FloatRange::Linear { min: 0.0, max: 16.0 })
            .with_smoother(SmoothingStyle::Linear(5.0)),
        vt5_low_boost_freq: EnumParam::new("VT-5 Low Boost Freq", Vt5LowBoostFreq::Hz60),
        vt5_low_cut: FloatParam::new("VT-5 Low Cut", lc, FloatRange::Linear { min: 0.0, max: 18.0 })
            .with_smoother(SmoothingStyle::Linear(5.0)),
        vt5_low_cut_freq: EnumParam::new("VT-5 Low Cut Freq", Vt5LowCutFreq::Hz100),
        vt5_mid_cut: FloatParam::new("VT-5 Mid Cut", mc, FloatRange::Linear { min: 0.0, max: 16.0 })
            .with_smoother(SmoothingStyle::Linear(5.0)),
        vt5_mid_cut_freq: EnumParam::new("VT-5 Mid Cut Freq", Vt5MidCutFreq::Hz400),
        vt5_high_boost: FloatParam::new("VT-5 High Boost", hb, FloatRange::Linear { min: 0.0, max: 14.0 })
            .with_smoother(SmoothingStyle::Linear(5.0)),
        vt5_high_boost_freq: EnumParam::new("VT-5 High Boost Freq", Vt5HighBoostFreq::Khz8),
        vt5_hf_q: FloatParam::new("VT-5 HF Q", q, FloatRange::Linear { min: 0.6, max: 1.7 })
            .with_smoother(SmoothingStyle::Linear(5.0)),
        vt5_high_cut: FloatParam::new("VT-5 High Cut", hc, FloatRange::Linear { min: 0.0, max: 14.0 })
            .with_smoother(SmoothingStyle::Linear(5.0)),
        vt5_high_cut_freq: EnumParam::new("VT-5 High Cut Freq", Vt5HighCutFreq::Khz10),
        ..PultecParams::default()
    };
    p.low_boost.smoothed.reset(0.0);
    p.low_atten.smoothed.reset(0.0);
    p.high_boost.smoothed.reset(0.0);
    p.bandwidth.smoothed.reset(5.0);
    p.high_atten.smoothed.reset(0.0);
    p.output_trim.smoothed.reset(0.0);
    p.vt5_input_db.smoothed.reset(0.0);
    p.vt5_low_boost.smoothed.reset(lb);
    p.vt5_low_cut.smoothed.reset(lc);
    p.vt5_mid_cut.smoothed.reset(mc);
    p.vt5_high_boost.smoothed.reset(hb);
    p.vt5_hf_q.smoothed.reset(q);
    p.vt5_high_cut.smoothed.reset(hc);
    Arc::new(p)
}

#[test]
fn qa_9_vt5_constant_latency_pdc_and_isolation_and_hostile_safety() {
    let sr = 48_000.0_f32;
    let configs = [
        ("VT5 OS=1x", Oversampling::X1, true, true),
        ("VT5 OS=2x", Oversampling::X2, true, true),
        ("VT5 OS=4x", Oversampling::X4, true, true),
        ("VT5 EQ_In=false", Oversampling::X2, false, true),
        ("VT5 Power=false", Oversampling::X2, true, false),
    ];

    for (label, os, eq_in, power) in configs {
        let mut p = PultecEqp1a {
            params: build_vt5_params(os, eq_in, power, 0.0, 0.0, 0.0, 0.0, 0.6, 0.0),
            ..Default::default()
        };
        assert_eq!(init_plugin(&mut p, sr, 2), 59, "PDC mismatch for {label}");

        let mut buf = vec![vec![0.0_f32; 160]; 2];
        buf[0][0] = 0.25;
        buf[1][0] = 0.25;
        process_block(&mut p, &mut buf);

        let (peak_idx, peak_val) = buf[0]
            .iter()
            .enumerate()
            .fold((0usize, 0.0_f32), |(bi, bv), (i, &v)| {
                if v.abs() > bv {
                    (i, v.abs())
                } else {
                    (bi, bv)
                }
            });
        assert_eq!(peak_idx, 59, "Impulse peak mismatch for {label} (peak={peak_val})");
    }

    // L/R channel isolation (< -140 dBFS = 1e-7) with heavy VT-5 EQ & saturation
    let amp_m6 = 10.0_f64.powf(-6.0 / 20.0);
    for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
        let mut iso = PultecEqp1a {
            params: build_vt5_params(os, true, true, 10.0, 6.0, 8.0, 9.0, 1.2, 5.0),
            ..Default::default()
        };
        init_plugin(&mut iso, sr, 2);

        let mut buf = vec![vec![0.0_f32; 4096], vec![0.0_f32; 4096]];
        for (i, slot) in buf[0].iter_mut().enumerate() {
            *slot = (amp_m6 * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).sin()) as f32;
        }
        process_block(&mut iso, &mut buf);

        let right_peak = buf[1].iter().fold(0.0_f32, |m, &v| m.max(v.abs()));
        assert!(
            right_peak < 1e-7,
            "VT-5 L->R bleed exceeded -140 dBFS for {os:?}: right_peak={right_peak:.3e}"
        );
    }

    // Hostile signal safety (NaN, +Inf, -Inf, subnormals, +30 dBFS) + clean recovery
    let mut hostile = PultecEqp1a {
        params: build_vt5_params(Oversampling::X2, true, true, 8.0, 5.0, 6.0, 7.0, 1.0, 4.0),
        ..Default::default()
    };
    init_plugin(&mut hostile, sr, 2);
    let mut hbuf = vec![vec![0.0_f32; 128]; 2];
    for (idx, &v) in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1e-38_f32, 31.6_f32, -31.6_f32]
        .iter()
        .enumerate()
    {
        hbuf[0][idx * 8] = v;
        hbuf[1][idx * 8] = -v;
    }
    process_block(&mut hostile, &mut hbuf);
    for ch in &hbuf {
        for &y in ch {
            assert!(y.is_finite() && y.abs() < 16.0, "VT-5 hostile leak: {y}");
        }
    }
    let mut rec = vec![vec![0.0_f32; 2400]; 2];
    let amp_m12 = 10.0_f64.powf(-12.0 / 20.0);
    for i in 0..2400 {
        let s = (amp_m12 * (2.0 * PI * 1_000.0 * i as f64 / sr as f64).sin()) as f32;
        rec[0][i] = s;
        rec[1][i] = s;
    }
    process_block(&mut hostile, &mut rec);
    for ch in &rec {
        for &y in ch {
            assert!(y.is_finite() && y.abs() < 16.0);
        }
    }
}

#[test]
fn qa_10_dual_mode_click_free_switching_and_vt5_cpu_budget() {
    let sr = 48_000.0_f32;

    // 1. Rapid 1A <-> VT-5 switching under active -12 dBFS multi-tone audio
    let mut plugin = PultecEqp1a::default();
    let p_1a = active_qa_params(Oversampling::X2);
    let p_vt5 = build_vt5_params(Oversampling::X2, true, true, 6.0, 4.0, 4.0, 5.0, 0.9, 3.0);
    plugin.params = p_1a.clone();
    init_plugin(&mut plugin, sr, 2);

    let total = 96_000usize; // 2 seconds
    let blk = 256usize;
    let mut prev = [0.0_f32; 2];
    let mut max_delta = 0.0_f32;
    let mut toggles = 0usize;
    let mut next_toggle = 1_200usize;

    for start in (0..total).step_by(blk) {
        let len = (total - start).min(blk);
        if start >= next_toggle {
            toggles += 1;
            plugin.params = if toggles % 2 == 1 {
                p_vt5.clone()
            } else {
                p_1a.clone()
            };
            // Alternate between full-settle (25 ms) and rapid mid-fade reversals (4 ms)
            next_toggle = start + if toggles.is_multiple_of(3) { 192 } else { 1_200 };
        }

        let mut chs = vec![vec![0.0_f32; len]; 2];
        for i in 0..len {
            let t = (start + i) as f64 / sr as f64;
            let s = (0.11 * (2.0 * PI * 55.0 * t).sin()
                + 0.08 * (2.0 * PI * 440.0 * t).sin()
                + 0.04 * (2.0 * PI * 3_500.0 * t).sin()
                + 0.02 * (2.0 * PI * 12_000.0 * t).sin()) as f32;
            chs[0][i] = s;
            chs[1][i] = s;
        }
        process_block(&mut plugin, &mut chs);

        for (i, (&y0, &y1)) in chs[0].iter().zip(chs[1].iter()).enumerate() {
            let n = start + i;
            for (c, y) in [(0usize, y0), (1usize, y1)] {
                assert!(y.is_finite() && y.abs() < 8.0, "Dual-mode runaway at n={n}: {y}");
                if n > 128 {
                    let d = (y - prev[c]).abs();
                    max_delta = max_delta.max(d);
                    assert!(
                        d < 0.35,
                        "Click during 1A<->VT-5 switch at n={n} ch={c}: delta={d:.4} ({} -> {y})",
                        prev[c]
                    );
                }
                prev[c] = y;
            }
        }
    }
    println!("DUAL_MODE_SWITCH_QA: toggles={toggles}, max_delta={max_delta:.4}");

    // 2. Real-time VT-5 CPU budget benchmark (10s stereo @ 48 kHz across 1x / 2x / 4x)
    let total_frames = 480_000usize;
    let block_size = 512usize;
    let blocks = total_frames / block_size;
    let amp = 10.0_f64.powf(-12.0 / 20.0);
    let mut template = vec![vec![0.0_f32; block_size]; 2];
    for i in 0..block_size {
        let s = (amp * (2.0 * PI * 440.0 * i as f64 / sr as f64).sin()) as f32;
        template[0][i] = s;
        template[1][i] = s;
    }

    for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
        let mut p = PultecEqp1a {
            params: build_vt5_params(os, true, true, 8.0, 6.0, 6.0, 7.0, 1.0, 5.0),
            ..Default::default()
        };
        init_plugin(&mut p, sr, 2);

        let mut work = template.clone();
        process_block(&mut p, &mut work);

        let t0 = Instant::now();
        for b in 0..blocks {
            work[0].copy_from_slice(&template[0]);
            work[1].copy_from_slice(&template[1]);
            work[0][0] += (b as f32) * 1e-7;
            process_block(&mut p, &mut work);
        }
        let elapsed = t0.elapsed();
        let ms = elapsed.as_secs_f64() * 1_000.0;
        let pct = (elapsed.as_secs_f64() / (blocks * block_size) as f64 * sr as f64) * 100.0;
        println!("VT5_CPU_BENCH {os:?}: elapsed={ms:.2} ms for 10.0s stereo 48kHz -> {pct:.2}% of 1 core");

        #[cfg(not(debug_assertions))]
        if os == Oversampling::X2 {
            assert!(
                pct < 10.0,
                "VT-5 OS=2x single-core CPU usage too high: {pct:.2}% (limit < 10.0%)"
            );
        }
    }
}

#[test]
fn qa_11_vt5_odd_buffers_reset_silence_and_inactive_engine_skip() {
    let rates = [44_100.0_f32, 48_000.0, 88_200.0, 96_000.0, 176_400.0, 192_000.0];
    let odd_sizes = [1usize, 7, 13, 64, 513, 2048];
    let amp = 10.0_f64.powf(-12.0 / 20.0);

    // 1. VT-5 multi-sample-rate & odd-buffer stability across OS = 1x / 2x / 4x.
    for &sr in &rates {
        for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
            let mut plugin = PultecEqp1a {
                params: build_vt5_params(os, true, true, 8.0, 5.0, 6.0, 7.0, 1.0, 4.0),
                ..Default::default()
            };
            assert_eq!(init_plugin(&mut plugin, sr, 2), 59);

            let mut sample_idx = 0usize;
            let mut prev = [0.0_f32; 2];
            for &bsize in &odd_sizes {
                let mut chs = vec![vec![0.0_f32; bsize]; 2];
                for i in 0..bsize {
                    let s = (amp
                        * (2.0 * PI * 440.0 * (sample_idx + i) as f64 / sr as f64).sin())
                        as f32;
                    chs[0][i] = s;
                    chs[1][i] = s;
                }
                process_block(&mut plugin, &mut chs);
                for (i, (&y0, &y1)) in chs[0].iter().zip(chs[1].iter()).enumerate() {
                    for (c, y) in [(0usize, y0), (1usize, y1)] {
                        assert!(
                            y.is_finite() && y.abs() < 16.0,
                            "VT-5 unstable at sr={sr}, os={os:?}, n={}: {y}",
                            sample_idx + i
                        );
                        if sample_idx + i > 128 {
                            let d = (y - prev[c]).abs();
                            assert!(
                                d < 0.20,
                                "VT-5 click at sr={sr}, os={os:?}, ch={c}, n={}: delta={d:.5}",
                                sample_idx + i
                            );
                        }
                        prev[c] = y;
                    }
                }
                sample_idx += bsize;
            }
        }
    }

    // 2. VT-5 steady-state fast path vs frame-by-frame equivalence across 1x / 2x / 4x.
    let sr = 48_000.0_f32;
    for os in [Oversampling::X1, Oversampling::X2, Oversampling::X4] {
        let p_fast_arc = build_vt5_params(os, true, true, 6.0, 4.0, 5.0, 6.0, 1.1, 4.0);
        let p_frame_arc = build_vt5_params(os, true, true, 6.0, 4.0, 5.0, 6.0, 1.1, 4.0);
        let mut p_fast = PultecEqp1a {
            params: p_fast_arc,
            ..Default::default()
        };
        let mut p_frame = PultecEqp1a {
            params: p_frame_arc,
            ..Default::default()
        };
        init_plugin(&mut p_fast, sr, 2);
        init_plugin(&mut p_frame, sr, 2);

        let total = 2048usize;
        let mut buf_fast = vec![vec![0.0_f32; total]; 2];
        for i in 0..total {
            let t = i as f64 / sr as f64;
            let s = (0.20 * (2.0 * PI * 90.0 * t).sin() + 0.12 * (2.0 * PI * 4_500.0 * t).sin()) as f32;
            buf_fast[0][i] = s;
            buf_fast[1][i] = s;
        }
        let orig = buf_fast.clone();
        process_block(&mut p_fast, &mut buf_fast);

        let vt5_s = Vt5EqSettings {
            low_boost_freq_hz: Vt5LowBoostFreq::Hz60.freq_hz(),
            low_boost_db: 6.0,
            low_cut_freq_hz: Vt5LowCutFreq::Hz100.freq_hz(),
            low_cut_db: 4.0,
            mid_cut_freq_hz: Vt5MidCutFreq::Hz400.freq_hz(),
            mid_cut_db: 5.0,
            high_boost_freq_hz: Vt5HighBoostFreq::Khz8.freq_hz(),
            high_boost_db: 6.0,
            hf_q: 1.1,
            high_cut_freq_hz: Vt5HighCutFreq::Khz10.freq_hz(),
            high_cut_db: 4.0,
        };
        let eq1a_def = PassiveEqSettings::default();
        let sil = sr as usize;
        let jdec = p_frame.jewel_decay;
        let mut max_diff = 0.0_f32;
        for i in 0..total {
            let out = p_frame.process_frame_dual(
                [orig[0][i] as f64, orig[1][i] as f64],
                2,
                EqModel::Vt5,
                true,
                true,
                os,
                &eq1a_def,
                &vt5_s,
                0.0,
                0.0,
                sil,
                jdec,
                LowFreq::Hz60,
                HighFreq::Khz8,
                HighAttenFreq::Khz10,
                Vt5LowBoostFreq::Hz60,
                Vt5LowCutFreq::Hz100,
                Vt5MidCutFreq::Hz400,
                Vt5HighBoostFreq::Khz8,
                Vt5HighCutFreq::Khz10,
            );
            max_diff = max_diff.max((buf_fast[0][i] - out[0]).abs());
            max_diff = max_diff.max((buf_fast[1][i] - out[1]).abs());
        }
        assert!(
            max_diff < 1e-6,
            "VT-5 fast-path vs frame-by-frame mismatch for {os:?}: max_diff={max_diff:.3e}"
        );
    }

    // 3. VT-5 reset() zero-tail-bleed & subnormal idle auto-sleep hygiene.
    let mut vt5_reset = PultecEqp1a {
        params: build_vt5_params(Oversampling::X2, true, true, 12.0, 0.0, 0.0, 8.0, 1.4, 0.0),
        ..Default::default()
    };
    init_plugin(&mut vt5_reset, sr, 2);
    let mut hot = vec![vec![0.35_f32; 2048]; 2];
    process_block(&mut vt5_reset, &mut hot);
    vt5_reset.reset();
    let mut silent = vec![vec![0.0_f32; 256]; 2];
    process_block(&mut vt5_reset, &mut silent);
    let bleed = silent[0]
        .iter()
        .chain(silent[1].iter())
        .fold(0.0_f32, |m, &v| m.max(v.abs()));
    assert!(
        bleed < 1e-6,
        "VT-5 reset() leaked tail after reset (exceeded -120 dBFS / dither floor): {bleed:.3e}"
    );

    // Compare against a clean freshly initialized instance on zeros -> must match bit-for-bit.
    let mut fresh_vt5 = PultecEqp1a {
        params: build_vt5_params(Oversampling::X2, true, true, 12.0, 0.0, 0.0, 8.0, 1.4, 0.0),
        ..Default::default()
    };
    init_plugin(&mut fresh_vt5, sr, 2);
    let mut fresh_silent = vec![vec![0.0_f32; 256]; 2];
    process_block(&mut fresh_vt5, &mut fresh_silent);
    assert_eq!(
        silent, fresh_silent,
        "VT-5 post-reset output must match a fresh zero-state instance bit-for-bit"
    );

    // Feed subnormals (1e-30) into settled VT-5 -> enters auto-sleep cleanly and outputs exact 0.0.
    for _ in 0..(3 * 48_000 / 512) {
        let mut denorm_buf = vec![vec![1e-30_f32; 512]; 2];
        process_block(&mut vt5_reset, &mut denorm_buf);
        if vt5_reset.is_sleeping {
            break;
        }
    }
    assert!(vt5_reset.is_sleeping, "VT-5 failed to enter auto-sleep on subnormal silence");
    let mut verify_sleep = vec![vec![1e-30_f32; 256]; 2];
    process_block(&mut vt5_reset, &mut verify_sleep);
    for ch in &verify_sleep {
        for &y in ch {
            assert_eq!(y, 0.0_f32);
        }
    }

    // 4. Inactive engine bypass verification:
    // While running settled EQP-1A, VT-5 internal states must remain untouched (0.0); and vice versa.
    let mut p_1a_only = PultecEqp1a {
        params: active_qa_params(Oversampling::X2),
        ..Default::default()
    };
    init_plugin(&mut p_1a_only, sr, 2);
    let mut tone = vec![vec![0.25_f32; 1024]; 2];
    process_block(&mut p_1a_only, &mut tone);
    // Feeding a pure zero impulse into a freshly isolated VT-5 step without touching EQP-1A should stay exact 0.0.
    let vt5_probe = p_1a_only.vt5_channels[0].process_simple(
        0.0,
        Oversampling::X2,
        true,
        &Vt5EqSettings::default(),
        0.0,
        0.0,
    );
    assert_eq!(
        vt5_probe, 0.0,
        "Inactive VT-5 engine was unexpectedly clocked during EQP-1A processing"
    );

    let mut p_vt5_only = PultecEqp1a {
        params: build_vt5_params(Oversampling::X2, true, true, 8.0, 4.0, 5.0, 6.0, 1.0, 3.0),
        ..Default::default()
    };
    init_plugin(&mut p_vt5_only, sr, 2);
    let mut tone2 = vec![vec![0.25_f32; 1024]; 2];
    process_block(&mut p_vt5_only, &mut tone2);
    let eq1a_probe = p_vt5_only.channels[0].process_simple(
        0.0,
        Oversampling::X2,
        true,
        &PassiveEqSettings::default(),
        0.0,
    );
    assert_eq!(
        eq1a_probe, 0.0,
        "Inactive EQP-1A engine was unexpectedly clocked during VT-5 processing"
    );
}

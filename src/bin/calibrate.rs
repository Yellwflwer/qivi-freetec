use pultec_eqp1a::dsp::passive_eq::PassiveEqSettings;
use pultec_eqp1a::dsp::FullChannelDsp;
use pultec_eqp1a::params::Oversampling;
use std::f64::consts::PI;

const SAMPLE_RATE: f64 = 48_000.0;

fn measure_freq_response_db(freq_hz: f64, settings: &PassiveEqSettings, os: Oversampling) -> f64 {
    let mut dsp = FullChannelDsp::new(SAMPLE_RATE);

    let amp = 10.0_f64.powf(-18.0 / 20.0); // -18 dBFS nominal test tone
    let settle = 12_000usize; // 0.25s
    let measure = 12_000usize; // 0.25s

    let mut in_sq = 0.0;
    let mut out_sq = 0.0;
    for n in 0..(settle + measure) {
        let x = amp * (2.0 * PI * freq_hz * n as f64 / SAMPLE_RATE).sin();
        let y = dsp.process_simple(x, os, true, settings, 0.0);

        if n >= settle {
            in_sq += x * x;
            out_sq += y * y;
        }
    }

    20.0 * ((out_sq / measure as f64).sqrt() / (in_sq / measure as f64).sqrt()).log10()
}

fn measure_thd(freq_hz: f64, level_dbfs: f64, os: Oversampling) -> (f64, f64, f64, f64) {
    let mut dsp = FullChannelDsp::new(SAMPLE_RATE);
    let flat = PassiveEqSettings::default();

    let amp = 10.0_f64.powf(level_dbfs / 20.0);
    let settle = 12_000usize;
    let n_fft = 4_800usize; // Exact integer cycles for 100 Hz and 1 kHz at 48 kHz

    let mut re = [0.0_f64; 6];
    let mut im = [0.0_f64; 6];

    for n in 0..(settle + n_fft) {
        let x = amp * (2.0 * PI * freq_hz * n as f64 / SAMPLE_RATE).sin();
        let y = dsp.process_simple(x, os, true, &flat, 0.0);

        if n >= settle {
            let k = n - settle;
            for h in 1..=5 {
                let angle = 2.0 * PI * (freq_hz * h as f64) * k as f64 / SAMPLE_RATE;
                re[h] += y * angle.cos();
                im[h] += y * angle.sin();
            }
        }
    }

    let mag = |h: usize| -> f64 { (2.0 * re[h].hypot(im[h]) / n_fft as f64).max(1e-12) };
    let h1 = mag(1);
    let h2 = mag(2);
    let h3 = mag(3);
    let harm_rms = (2..=5).map(|h| mag(h).powi(2)).sum::<f64>().sqrt();
    let thd_pct = 100.0 * harm_rms / h1;
    let gain_db = 20.0 * (h1 / amp).log10();
    let h2_db = 20.0 * (h2 / h1).log10();
    let h3_db = 20.0 * (h3 / h1).log10();
    (gain_db, thd_pct, h2_db, h3_db)
}

fn main() {
    let freqs = [
        20.0, 30.0, 60.0, 80.0, 100.0, 200.0, 550.0, 620.0, 1_000.0, 1_800.0, 2_000.0, 3_000.0,
        5_000.0, 6_200.0, 7_000.0, 8_000.0, 10_000.0, 12_000.0, 16_000.0, 20_000.0,
    ];

    let presets: [(&str, PassiveEqSettings); 12] = [
        ("Flat", PassiveEqSettings::default()),
        (
            "LB10",
            PassiveEqSettings {
                low_freq_hz: 60.0,
                low_boost: 10.0,
                ..Default::default()
            },
        ),
        (
            "LA10",
            PassiveEqSettings {
                low_freq_hz: 60.0,
                low_atten: 10.0,
                ..Default::default()
            },
        ),
        (
            "HB10_Sharp",
            PassiveEqSettings {
                high_freq_hz: 8_000.0,
                high_boost: 10.0,
                bandwidth: 0.0,
                ..Default::default()
            },
        ),
        (
            "HB10_Broad",
            PassiveEqSettings {
                high_freq_hz: 8_000.0,
                high_boost: 10.0,
                bandwidth: 10.0,
                ..Default::default()
            },
        ),
        (
            "HA10_5k",
            PassiveEqSettings {
                high_atten: 10.0,
                high_atten_freq_hz: 5_000.0,
                ..Default::default()
            },
        ),
        (
            "HA10_10k",
            PassiveEqSettings {
                high_atten: 10.0,
                high_atten_freq_hz: 10_000.0,
                ..Default::default()
            },
        ),
        (
            "HA10_20k",
            PassiveEqSettings {
                high_atten: 10.0,
                high_atten_freq_hz: 20_000.0,
                ..Default::default()
            },
        ),
        (
            "UADx_Dome",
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
        ),
        (
            "UADx_Mod",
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
        ),
        (
            "UADx_MaxA",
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
        ),
        (
            "UADx_MaxB",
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
        ),
    ];

    println!("=== QIVI FREETEC EQP-1A FREQUENCY SWEEP (48 kHz, -18 dBFS, 2x FIR OS, dB) ===");
    print!("Freq_Hz");
    for (name, _) in &presets {
        print!(",{name}");
    }
    println!();

    for &f in &freqs {
        print!("{f:.0}");
        for (_, settings) in &presets {
            let db = measure_freq_response_db(f, settings, Oversampling::X2);
            print!(",{db:+.2}");
        }
        println!();
    }

    println!();
    println!("=== QIVI FREETEC EQP-1A THD HARMONIC SPECTRA (48 kHz, Flat EQ, 4x FIR OS) ===");
    println!("Freq_Hz,Input_dBFS,Gain_dB,THD_Pct,H2_dBc,H3_dBc");
    for &f in &[100.0, 1_000.0] {
        for &lvl in &[-18.0, -12.0, -6.0, 0.0] {
            let (gain_db, thd, h2_db, h3_db) = measure_thd(f, lvl, Oversampling::X4);
            println!("{f:.0},{lvl:+.0},{gain_db:+.2},{thd:.4},{h2_db:+.1},{h3_db:+.1}");
        }
    }
}

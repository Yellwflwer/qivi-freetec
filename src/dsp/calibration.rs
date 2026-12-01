//! Physical 1951 Pultec EQP-1A schematic constants (DWG. E-72,658-2 & Owner's Manual Pages 1, 3, 5, 6).

/// High Boost potentiometer (`10 kΩ` Linear JU-1031, `V_in <-> V_A`).
pub const PASSIVE_R_HB_POT: f64 = 10_000.0;

/// High Atten potentiometer (`1 kΩ` Linear JU-1021, `V_A <-> V_B`).
pub const PASSIVE_R_HA_POT: f64 = 1_000.0;

/// Shunt isolation resistor (`12 kΩ`, `V_out <-> V_B`).
pub const PASSIVE_R_12K: f64 = 12_000.0;

/// Bandwidth damping potentiometer (`2.645 kΩ` calibrated to UADx Broad dome Q, `+10.82 dB` @ `8 kHz`).
pub const PASSIVE_R_BW_POT: f64 = 2_645.0;

/// Winding DC resistance in series with the High Boost tapped RLC branch (ohms).
/// Yields `+19.80 dB` at Sharp (`bw = 0`) and naturally drops to `+10.82 dB` at Broad (`bw = 1.0`).
pub const PASSIVE_R_DCR: f64 = 195.6;

/// Per-tap characteristic impedance (`w0 * L`, ohms) for the tapped `150 / 100 / 50 / 33.3 mH`
/// High Boost inductor across the 7 KCS positions (`3..16 kHz`).
#[inline]
pub fn rlc_z_char_for_kcs(f_hf: f64) -> f64 {
    if f_hf <= 3_500.0 {
        2_586.0
    } else if f_hf <= 4_500.0 {
        2_529.0
    } else if f_hf <= 6_500.0 {
        2_998.0
    } else if f_hf <= 9_000.0 {
        2_454.0
    } else if f_hf <= 11_000.0 {
        1_932.0
    } else if f_hf <= 14_000.0 {
        2_368.0
    } else {
        4_882.0
    }
}

/// Uniform 1951 schematic High Atten series damping resistor (ohms) for `5 / 10 / 20 kHz`.
pub const PASSIVE_R_HA_SER_5K: f64 = 93.0;
pub const PASSIVE_R_HA_SER_10K: f64 = 93.0;
pub const PASSIVE_R_HA_SER_20K: f64 = 93.0;

/// Exact analytical flat divider insertion loss (dB):
/// `R_shunt_flat = (1k * 12k) / (1k + 12k) = 12_000 / 13 Ω`,
/// `20 * log10((10k + R_shunt_flat) / R_shunt_flat) = 20 * log10(71 / 6) = 21.462155050449326 dB`.
pub const PASSIVE_INSERTION_LOSS_DB: f64 = 21.462155050449326;

/// Maximum low-frequency shelf boost (dB).
pub const LOW_BOOST_MAX_DB: f64 = 13.5;

/// Maximum low-frequency shelf attenuation (dB).
pub const LOW_ATTEN_MAX_DB: f64 = 17.5;

/// Maximum high-frequency RLC peak boost when bandwidth is at Sharp (`0.0`) (dB).
pub const HF_BOOST_SHARP_MAX_DB: f64 = 18.0;

/// Maximum high-frequency RC shelf attenuation (dB).
pub const HF_ATTEN_MAX_DB: f64 = 16.0;

/// Tube makeup gain unity-plus offset (dB, calibrated to UADx flat `1 kHz = +1.144 dB`).
pub const MAKEUP_GAIN_OFFSET_DB: f64 = 1.144;

/// Nominal tube stage drive scalar.
pub const TUBE_DRIVE: f64 = 1.0;

/// Nominal transformer saturation scalar.
pub const TRANSFORMER_SAT: f64 = 1.0;

/// Single 1st-order combined transformer subsonic roll-off + DC blocker corner frequency (Hz).
pub const SUBSONIC_HP_HZ: f64 = 0.95;

/// Low Boost rheostat maximum resistance (ohms, `LB = 10 @ 60 Hz` -> `+16.02 dB` @ `20 Hz`).
pub const LOW_BOOST_R_MAX: f64 = 12_200.0;

/// Low Atten effective maximum resistance (ohms, `LA = 10 @ 60 Hz` -> `-20.01 dB` @ `20 Hz`).
pub const LOW_ATTEN_R_MAX: f64 = 120_500.0;

/// Low-boost capacitor scaling constant (`C_LB = LOW_BOOST_CAP_SCALE / cps_hz`, `~0.498 µF` @ `60 Hz`).
pub const LOW_BOOST_CAP_SCALE: f64 = 29.85e-6;

/// Low-attenuation capacitor scaling constant (`C_LA = LOW_ATTEN_CAP_SCALE / cps_hz`, `~0.0172 µF` @ `60 Hz`).
pub const LOW_ATTEN_CAP_SCALE: f64 = 1.033e-6;

/// Per-tap High Atten capacitor for `ATTEN SEL = 5 kHz` (`-20.47 dB` @ `20 kHz`, Farads).
pub const HIGH_ATTEN_CAP_5K: f64 = 308.5e-9;

/// Per-tap High Atten capacitor for `ATTEN SEL = 10 kHz` (`-19.43 dB` @ `20 kHz`, Farads).
pub const HIGH_ATTEN_CAP_10K: f64 = 137.5e-9;

/// Per-tap High Atten capacitor for `ATTEN SEL = 20 kHz` (`-16.93 dB` @ `20 kHz`, Farads).
pub const HIGH_ATTEN_CAP_20K: f64 = 80.0e-9;

/// Returns `(c_ha_nom, r_ha_ser)` for the selected High Atten frequency tap.
#[inline]
pub fn high_atten_rc_for_tap(f_ha_sel: f64) -> (f64, f64) {
    if f_ha_sel <= 7_500.0 {
        (HIGH_ATTEN_CAP_5K, PASSIVE_R_HA_SER_5K)
    } else if f_ha_sel <= 15_000.0 {
        (HIGH_ATTEN_CAP_10K, PASSIVE_R_HA_SER_10K)
    } else {
        (HIGH_ATTEN_CAP_20K, PASSIVE_R_HA_SER_20K)
    }
}

/// Peerless S-217-D Zobel network corner frequency (Hz) and shelf depth (`-0.333 dB @ 20 kHz` rel `1 kHz`).
pub const PEERLESS_ZOBEL_HZ: f64 = 18_000.0;
pub const PEERLESS_ZOBEL_DEPTH: f64 = 0.0538;

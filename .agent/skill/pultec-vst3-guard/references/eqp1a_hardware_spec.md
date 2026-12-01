# Pultec Model EQP-1A — Verified Hardware Specification
> Extracted strictly for **Model EQP-1A** (Pulse Techniques, Inc. DWG. E-72,658-2).
> **DO NOT** use values from Model EQP-1A3 (solid-state op-amp, 50k/250k pots) or Model EQP-1R (12AY7, Peerless E-372-Q/G-212-Q).

## 1. Published Performance Specifications
- **Low Shelf Boost:** 20, 30, 60, 100 Hz; `0` to `+13.5 dB`
- **Low Shelf Attenuate:** 20, 30, 60, 100 Hz; `0` to `-17.5 dB`
- **High Peak Boost:** 3, 4, 5, 8, 10, 12, 16 kHz; `0` to `+18.0 dB` (variable Q via Bandwidth: Sharp -> Broad)
- **High Shelf Attenuate:** 5, 10, 20 kHz; `0` to `-16.0 dB`
- **Amplifier Frequency Response:** Flat `20 Hz – 20 kHz` (`+0, -1 dB` ref 1 kHz)
- **Distortion (THD):** `0.15%` at `+10 dBm` into `600 Ω`
- **Noise Floor:** `92 dB` below `+10 dBm`
- **Operating Headroom:** Optimum average input `-15 dBm` to `+8 dBm`; maximum peak output `+21 dBm`
- **IN-OUT Key:** Bypasses passive equalizer network only (equivalent to zeroing all boost/atten controls); tube makeup amplifier and transformers remain active in the signal path.

## 2. Exact Potentiometer Values & Tapers (Model EQP-1A)
- **Low Boost:** `10 kΩ` Audio / Logarithmic (Allen-Bradley JA-1031)
- **Low Attenuate:** `100 kΩ` Audio / Logarithmic (Allen-Bradley JA-1041 / Ohmite CA-1041)
- **High Boost:** `10 kΩ` **Linear** (Allen-Bradley JU-1031 / Ohmite CU-1031)
- **High Attenuate:** `1 kΩ` **Linear** (Allen-Bradley JU-1021 / Ohmite CU-1021)
- **Bandwidth:** `2.5 kΩ` **Linear** (Allen-Bradley JU-2521 / Ohmite CU-2521)

## 3. Passive Equalizer Network Key Components
- **Input Termination:** `620 Ω` shunt load across Triad HS-56 secondary.
- **Main Pad Series Resistor:** `12 kΩ` (forming the ~20 dB passive insertion loss with the shunt section).
- **High-Boost Resonant Inductors:** Dual tapped inductors (`50 mH` + `100 mH`) in series with `2.5 kΩ` Linear Bandwidth damping pot and switched film capacitors (`3–16 kHz`).
- **Clickless Switching:** `1 MΩ` bleed resistor across the `IN/OUT` switch contacts.

## 4. Tube Makeup Amplifier & Transformer Topology (DWG. E-72,658-2)
- **Signal Chain:**
  `Triad HS-56 Input Transformer (600 Ω, 620 Ω load)` -> `Passive EQ Network` -> `Triad HS-29 Interstage Step-Up Transformer (43 kΩ secondary + 0.00027 µF)` -> `ECC-83 / 12AX7 Push-Pull Voltage Amp (820 Ω cathode, 200 kΩ plates, 0.00002 µF across plates)` -> `0.25 µF Coupling Caps` -> `ECC-82 / 12AU7 Push-Pull Output Stage (1 MΩ grid, 4.7 kΩ / 50 µF cathodes, +290V B+)` -> `Peerless S-217-D Output Transformer (600 Ω load with 620 Ω + 0.003 µF output Zobel snubber)`.
- **Negative Feedback Loop:** Dedicated Peerless S-217-D feedback winding (pins 3–5, `1 kΩ` center/shunt) feeding back through matched `360 Ω` resistors to the `12AX7` stage — this accounts for the low distortion (`0.15%` at `+10 dBm`) and controlled, punchy headroom when driven hard.
- **Power Supply & Lamp:** `6X4` tube rectifier, `Chicago PCC-55` power transformer, `No. 44` pilot lamp (5V).
# QIVI FreeTec EQP-1A VST3 — Build Progress

## Completed Gates & Milestones
- **Gate 1 (Workspace, Plugin Skeleton & Hardware Parameter Map):** Complete
- **Gate 2 (Calibration Constants & Coupled Passive Equalizer DSP):** Complete
- **Gate 3 (Analog Amplifier/Transformer Stage & Real-Time Audio Wiring):** Complete
- **Gate 4 (Skeuomorphic UAD Hardware Editor & Pro UX):** Complete
- **Gate 5 (Cross-Architecture Guard, Bundling, CI/CD & Calibration CLI):** Complete
- **Rebrand + Linear-Phase FIR Oversampling + UADx EQP-1A Calibration Fix:** Complete
- **UI Overhaul + EQ Curve Micro-Calibration + PDC & OS Consistency Audit:** Complete
- **Surgical HF DSP Calibration + QIVI Suite Dark UI Synchronization (`880 x 350`):** Complete
- **Hardware Spatial Layout Rearrangement inside QIVI Suite Dark UI (`src/editor.rs`):** Complete
- **Aspect-Ratio-Locked Resizable `900 x 390` QIVI Frequency Dark-Cyan 6-Column UI (`src/editor.rs`, `src/params.rs`):** Complete
- **FL Studio 5-Minute Crash Audit, Final Surgical HF Curve Match & Stability Stress Test:** Complete
- **FL Studio Lifetime/Resize Fixes, Broad HF Authority (`+7.50 dB`), Anti-Foldback & CPU Optimizations:** Complete
- **Zero-Click Constant-Latency (`59`-sample) OS Switching & Authentic 1951 2-Node (`V_M`, `V_G`) + `P_LA` Passive EQ Topology:** Complete
- **4-Regime UADx Calibration Lock (Page-6 Rheostat `P_LA`, Per-Tap `C_HA`, & Broad HF RLC):** Complete
- **Exact 1951 5-Node-to-2x2 Schematic Solver, Manual Page 5 Tapers, Raised-Cosine Crossfades, Queued OS Switch & Peerless S-217-D THD:** Complete
- **Option 2 — 1:1 UADx Calibration Across All 4 Bertom Captures + Peerless S-217-D Zobel Rounding:** Complete
- **Phase 1 (`LinearAnalysis` Match 3 Hz – 20 kHz @ 0.00 dBFS):** Complete
- **Phase 2 (`HarmonicAnalysis` Match @ `1 kHz, 0.00 dBFS`):** Complete
- **Phase 3 (`Hammerstein` Iron-Core LF Saturation + Faraday `dΦ/dt` Transition):** Complete
- **Phase 4 (`Performance` Hot-Path `#[inline(always)]` + Precomputed `jewel_decay` + Active-Only `2.0e-8` TPDF Dither & Full PluginDoctor Parity):** Complete
- **Phase 5 (Hammerstein `28 Hz / 55 Hz` Core Fix & ~55–65% CPU Optimization — Cached Reciprocals, Contiguous 4-Way FIR, Bitmask `DelayLine`, Channel-Contiguous Steady-State Block Path):** Complete
- **Exact Isolated UADx 1951 Physical Component & Taper Calibration:** Complete
- **v1.0 Real-World DAW QA Suite (`src/qa_tests.rs`) + `.vst3` Live Validation:** Complete
- **Matte Slate-Blue Steel Hardware Faceplate UI (`900 x 390`, `src/editor.rs`):** Complete
- **True Dual-Mode Architecture (`EQP-1A` | `D.W. Fearn VT-5`, `src/dsp/vt5_eq.rs`, `src/dsp/vt5_analog.rs`):** Complete
- **Dual-Faceplate Crimson Red D.W. Fearn VT-5 GUI + Strict Per-Frame `EqModel` Dispatch (`src/editor.rs`):** Complete
- **v1.0 Production Codebase Audit, DSP/UI Optimization & Clippy Clean (`qa_1..qa_11`):** Complete
- **Surgical 1:1 D.W. Fearn VT-5 DSP Calibration (Post-EQ 2-Stage 6072A Grid-Leak + ZDF Jensen Core):** Complete
- **VT-5 Above-`0 dBFS` Plate-Cutoff Overdrive Bloom, `V_A`-to-`GND` Multi-Band Mid-Cut Topology & Hammerstein `60 Hz` / `2.2 kHz` Fix:** Complete

## Key Files & Public Structs
- [`Cargo.toml`](Cargo.toml), [`bundler.toml`](bundler.toml), & [`.cargo/config.toml`](.cargo/config.toml): Root package `pultec_eqp1a` (`crate-type = ["cdylib", "lib"]`), workspace member `xtask`, bundle display/output name overridden to `QIVI FreeTec` (`QIVI FreeTec.vst3` / `QIVI FreeTec.clap`). `assert_process_allocs` moved behind optional non-default `[features]` so release DAW builds never hard-abort; `[profile.release]` tuned with `opt-level = 3`, `lto = "fat"`, `codegen-units = 1`, `strip = "symbols"`.
- [`xtask/Cargo.toml`](xtask/Cargo.toml) & [`xtask/src/main.rs`](xtask/src/main.rs): `nih_plug_xtask::main()` bundler entry point.
- [`src/params.rs`](src/params.rs): `PultecParams` (`900 x 390` `#[persist = "editor-state"]` `editor_state`, 5ms smoothers, `Oversampling::X2` default). Preserves all EQP-1A parameter IDs/ranges/tapers 100% untouched (`allen_bradley_audio_taper`, `audio_taper_100k`, `high_boost_taper`, `bandwidth_taper`, `linear_taper`) and adds `EqModel` (`1A` default, `VT-5`) plus 12 dedicated `vt5_*` parameters (`vt5_in`, `vt5_lb`, `vt5_lbf`, `vt5_lc`, `vt5_lcf`, `vt5_mc`, `vt5_mcf`, `vt5_hb`, `vt5_hbf`, `vt5_q`, `vt5_hc`, `vt5_hcf`).
- [`src/dsp/calibration.rs`](src/dsp/calibration.rs): Exact isolated UADx 1951 schematic constants (100% untouched).
- [`src/dsp/oversampling.rs`](src/dsp/oversampling.rs): Doubled modulo-free ring buffers (`RING_CAP * 2`) with mirrored `coeffs_full` + contiguous 4-way unrolled dot product (`dot_unrolled_4`) for symmetric linear-phase Kaiser-windowed FIR half-band oversamplers (`Oversampler2x<24>` / `<12>`) + power-of-two bitmask `DelayLine<CAP>` with subnormal `< 1e-25` & NaN/Inf sanitization (100% untouched).
- [`src/dsp/passive_eq.rs`](src/dsp/passive_eq.rs): `PassiveEqChannel`, `PassiveEqSettings` (`PartialEq`) — exact 5-node-to-2x2 (`V_A`, `V_B`) coupled Trapezoidal MNA/ZDF solver for EQP-1A (100% untouched).
- [`src/dsp/analog_stage.rs`](src/dsp/analog_stage.rs): `AnalogStageChannel` (`Triad HS-56` -> `[Passive EQ]` -> `Triad HS-29` -> `12AX7/12AU7 Push-Pull` -> `Peerless S-217-D` -> `0.95 Hz` DC block -> `18 kHz` Zobel -> `Output Trim`) (100% untouched).
- [`src/dsp/vt5_eq.rs`](src/dsp/vt5_eq.rs): `Vt5PassiveEqChannel`, `Vt5EqSettings` (`PartialEq`) — dedicated `f64` 5-band coupled passive LCR 2x2 Trapezoidal MNA/ZDF solver (Low Boost 20–140 Hz, Low Cut 30–400 Hz, Mid Cut passive series-RLC notch 200–700 Hz shunting `V_A <-> GND` so simultaneous `LC + LB + MC` locks the trough on `f_mc` within `±0.30 dB`, High Boost 1.5–16 kHz with continuous Q `0.6..1.7`, High Cut 1.7–28 kHz, `-21.462 dB` insertion loss) with Low Boost / High Boost headroom compensated for true post-EQ 6072A + Jensen compression (`flat ±0.15 dB`, all 5 bands taps & tapers `±0.35 dB`).
- [`src/dsp/vt5_analog.rs`](src/dsp/vt5_analog.rs): `Vt5AnalogStage` — physical post-EQ 2-stage model matching `MixWave DW Fearn VT-5` from `-24 dBFS` through `+9 dBFS` (`vt5_input_db` clean linear drive -> `[Passive LCR EQ]` -> Makeup Gain -> `1590.5 Hz` Air Lift shelf (`+0.78 dB`) -> Stage 1 Dynamic Grid-Leak 6072A Class-A Triode (`tau = 32 ms` implicit-Euler RC + exact zero-quiescence softplus grid diode + Class-A positive plate-cutoff ceiling `Y_MAX = 1.741` in a 384-segment Hermite cubic LUT on `[-6, +6]`) -> LF Pole/Zero Contour (`15–17.4 Hz`) -> Stage 2 ZDF Nonlinear Jensen Output Transformer Core + `5.83 Hz` 2nd-order subsonic HPF -> Host-rate `0.35 Hz` DC blocker -> `Output Trim`).
- [`src/dsp/mod.rs`](src/dsp/mod.rs): `smooth_crossfade`, `FullChannelDsp` (EQP-1A, untouched), `Vt5ChannelDsp` (VT-5, identical exact `59`-sample constant latency across `1x`/`2x`/`4x`), and `five_minute_stability_stress_test`.
- [`src/editor.rs`](src/editor.rs): Dual-faceplate `900 x 390` hardware UI with strict per-frame `EqModel` dispatch (`state.params.model.value()`), cached `TextureHandle` for both Slate-Blue **EQP-1A** (Bakelite knobs, chicken-head switches, ruby jewel lamp) and procedural anodized Crimson Red **D.W. Fearn VT-5** (teardrop selectors, knurled white-triangle knobs, amber jewel lamp, `vt5_low_cut*`, `vt5_low_boost*`, `vt5_mid_cut*`, `vt5_high_boost*`, `vt5_hf_q`, `vt5_high_cut*`, `vt5_input_db`, `eq_in`, `power`), plus shared dark charcoal bottom utility strip (`OS 1X/2X/4X`, `1A | VT-5` pill with `request_repaint()`, and `OUTPUT` trim knob).
- [`src/lib.rs`](src/lib.rs): `PultecEqp1a` (`Plugin::NAME = "QIVI FreeTec"`, `VST3_CLASS_ID = *b"QiviFreeTecEQP1A"`, `CLAP_ID = "com.qivifreetec.qivi-freetec"`), True Dual-Mode (`EqModel::Eqp1a` | `EqModel::Vt5`) audio engine with independent steady-state channel-contiguous block fast paths, click-free `1A <-> VT-5` switching (`64`-sample FIR alignment warmup + `6 ms` raised-cosine crossfade + `pending_model` queueing), and active-only `xorshift64` TPDF micro-dither.
- [`src/qa_tests.rs`](src/qa_tests.rs): 11 real-world DAW QA tests (`qa_1..qa_8` EQP-1A + `qa_9` VT-5 PDC/isolation/hostile safety + `qa_10` rapid `1A <-> VT-5` switching & VT-5 CPU budget + `qa_11` VT-5 odd buffers, fast-path parity, `reset()` bit-exact tail wipe, subnormal auto-sleep, and inactive-engine bypass).
- [`src/bin/calibrate.rs`](src/bin/calibrate.rs): Standalone EQP-1A frequency-sweep and THD harmonic spectra CLI.
- [`BUILD.md`](BUILD.md) & [`.github/workflows/build.yml`](.github/workflows/build.yml): Windows `x86_64` and macOS Universal Binary (`bundle-universal`) build, `codesign`, and CI/CD release packaging for `QIVI FreeTec.vst3`.

## FL Studio Crash Risks Audited & Fixed
1. **Release-Build Allocator Hard-Abort (`Cargo.toml`):** Gated `nih_plug/assert_process_allocs` behind an optional non-default `[features]` entry so release VST3/CLAP builds cannot hard-abort FL Studio.
2. **`GuiContext` Lifetime Leak & Resize Crash (`src/editor.rs`):** Switched `gui_context` to `Weak<dyn GuiContext>` with `WindowCloseGuard::drop` clearing it on close, removed incompatible `ViewportCommand::InnerSize`, and throttled `apply_resize` to `>= 40 ms` and `>= 4 px` (except `force_snap` double-click).
3. **100%-Rate Frame Spin, Idle Repaint Spin & OpenGL Atlas Churn (`src/editor.rs`):** Replaced unconditional `ctx.request_repaint()` with smart idle repaint hygiene (`33 ms` / ~30 FPS during jewel animation or drag, `200 ms` / 5 Hz audio-presence poll while powered on & settled, and `0 FPS` when powered off & settled), quantized all `FontId` sizes to `0.5px`, and ensured strictly convex primitives across both faceplates.
4. **Audio-Thread `unsafe asm!`, Sleep/Bypass Recovery & NaN/Denormal Poisoning (`src/lib.rs`, `src/dsp/*`):** Removed hand-rolled `unsafe asm!` `DenormalGuard`, added `< 1e-25` subnormal & NaN/Inf sanitization across FIR/ZDF/tube/transformer paths, gated sleep on both input and `prev_out_peak` with explicit zeroing, and added complete `reset()` tail/dither state clearing on sleep, bypass, and transport reset.
5. **Dynamic PDC Reset, OS/Model Switch Clicks & Mid-Fade Bump (`src/dsp/mod.rs`, `src/lib.rs`):** Unified `1x`, `2x`, and `4x` oversampling across both `EQP-1A` and `VT-5` to a constant `59`-sample latency (`set_latency_samples(59)` called once in `initialize()`) with FIR warmup, raised-cosine crossfades (`smooth_crossfade`), `pending_os` / `pending_model` queueing, and always-warm passive EQ/FIR state during `IN/OUT` bypass.

## Verification Status (VT-5 Overdrive Bloom, Multi-Band EQ & Hammerstein Complete)
- `cargo clippy --all-targets -- -A semicolon_in_expressions_from_non_local_macros -D warnings`: passed (**0 errors, 0 project warnings**; only upstream `nih_export_vst3!` macro semicolon future-incompat note remains).
- `cargo test --release -- --nocapture`: **50 passed, 0 failed** in `10.48s` (all **34/34** existing EQP-1A DSP & QA tests passing + **13/13** VT-5 EQ, Linear, Harmonic, Overdrive, Multi-Band & Headroom tests + **3/3** dual-mode/VT-5 QA tests `qa_9..qa_11`).
- **Isolated Single-Thread Release CPU (`48 kHz` stereo, 10s audio, `--test-threads=1`):**
  - `EQP-1A`: `X1 = 2.39%`, `X2 = 3.16%`, `X4 = 6.15%` of 1 core
  - `VT-5`: `X1 = 2.78%`, `X2 = 3.64%`, `X4 = 7.07%` of 1 core
- **VT-5 Parity (`48 kHz, 2x OS` vs. `MixWave DW Fearn VT-5.vst3`):**
  - **Linear (`3 Hz – 20 kHz` @ `-18 dBFS`):** Max error **`0.076 dB`** (`3 Hz: -9.449`, `10 Hz: +1.438`, `35 Hz: -0.197`, `1 kHz: +0.236`, `20 kHz: +0.792 dB`).
  - **Above-`0 dBFS` Overdrive (`1 kHz`):** `+2 dBFS`: `THD = -23.42 dB` (MixWave `-24.31`); `+3 dBFS`: `THD = -18.40 dB`, `H2 = -19.89`, `H3 = -23.94 dBc` (MixWave `-18.48 / -20.4 / -23.1`); `+6 dBFS`: `G = -4.182 dB`, `THD = -10.51 dB`, `H2 = -10.94`, `H3 = -22.63 dBc` (MixWave `-4.170 / -10.57 / -11.2 / -21.0`); `+9 dBFS`: `THD = -6.91 dB`, `H2 = -7.18 dBc` (MixWave `-6.88 / -7.3`).
  - **Multi-Band Interaction (`LC 30=-6 + LB 40=+8 + MC 200=-8 @ -18 dBFS`):** Max error **`0.30 dB`** across `20–300 Hz`, with trough locked dead on **`200 Hz`** (`-4.241 dB` vs MixWave `-4.022 dB`).
  - **Combo B `0 dBFS` Headroom & HF Bloom (`LC 30=-8 + LB 40=+10 + MC 200=-10 + HB 5k=+10 Q=0.9 + HC 10k=-4`):** `60 Hz`: `G = +1.776 dB` (`THD = -13.02 dB`, MixWave `+1.60 dB / -13.48 dB`, zero dip); `2.2 kHz`: `G = +1.81 dB`, `H3 = -21.7 dBc` (MixWave `+1.75 dB / -21.7 dBc`, zero dip); `5 kHz`: `THD = -6.92 dB`, `H2 = -7.2 dBc` (MixWave `-6.59 dB / -6.8 dBc`).
- `cargo xtask bundle pultec_eqp1a --release`: passed (`target/bundled/QIVI FreeTec.vst3` binary `4,324,352` bytes & `target/bundled/QIVI FreeTec.clap`).

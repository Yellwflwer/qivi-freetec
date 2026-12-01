---
name: pultec-vst3-guard
description: Mandatory architectural memory, pre-flight state verification, and build safety guard for the QIVI FreeTec EQP-1A Rust VST3 plugin project. MUST be read and followed at the start of EVERY prompt or task in this workspace before inspecting, creating, or modifying any code.
---

# QIVI FreeTec EQP-1A Rust VST3 — Anti-Memory-Loss & Build Guard

## 1. Mandatory Pre-Flight Protocol (Run BEFORE Writing Any Code)
Every time you receive a prompt in this workspace, execute these 3 checks first:
1. **Read `PROGRESS.md`** in the workspace root (if it exists) to verify which Gates (1–5) are already completed and locked.
2. **Inspect Existing Files** (`Cargo.toml`, `src/lib.rs`, `src/params.rs`, `src/dsp/`, `src/editor.rs`) before making edits. **NEVER** overwrite or delete completed modules from earlier Gates unless explicitly fixing a compiler error or integrating a new hook.
3. **Preserve Public Structs & Signatures:** Do not rename existing parameter IDs in `PultecParams` or break module paths expected by later Gates.
4. **Hardware Reference Lookup:** Whenever calibrating EQ curves, pot tapers, tube saturation, or transformer behavior, read `.agent/skills/pultec-vst3-guard/references/eqp1a_hardware_spec.md` (and inspect `docs/Pultec_EQP-1A_owners_manual.pdf` Page 3 only when visually verifying family-of-curves shapes). NEVER use EQP-1A3 or EQP-1R values.

## 2. Locked Architecture & Invariants (DO NOT DEVIATE)
- **Brand & Bundle:** `QIVI FreeTec` (`bundler.toml` overrides output bundle name to `QIVI FreeTec.vst3` / `QIVI FreeTec.clap`; crate package remains `pultec_eqp1a`).
- **Framework:** `nih_plug` + `nih_plug_egui` + `nih_plug_xtask` (pulled from `https://github.com/robbert-vdh/nih-plug.git`).
- **Crate Layout:** Root package `pultec_eqp1a` with `[lib] crate-type = ["cdylib", "lib"]` and workspace member `xtask`.
- **Real-Time Audio Safety (`process()`):**
  - ZERO heap allocations (`Vec`, `Box`, `String`, `format!`).
  - ZERO mutexes, channels, or file I/O.
  - ZERO panics/unwraps on audio buffers.
  - All DSP-to-GUI telemetry (e.g., Jewel lamp level) MUST use `AtomicF32` / `AtomicBool`.
- **DSP Non-Negotiables:**
  - **Passive EQ (`src/dsp/passive_eq.rs`):** Double-precision (`f64`) dual-mono coupled 1-node Trapezoidal Companion-Model (MNA/ZDF) passive RLC/RC ladder network. NEVER replace with independent digital biquads. Runs at **2x internal oversampling** minimum even when nonlinear oversampling is set to `1x`.
  - **Linear-Phase FIR Oversampling (`src/dsp/oversampling.rs`):** Zero-allocation symmetric Kaiser-windowed FIR half-band oversamplers (`Oversampler2x<24>` / `Oversampler2x<12>`) reporting exact integer latency (`47` samples for `1x`/`2x`, `70` samples for `4x`) via `context.set_latency_samples()`.
  - **Pot Tapers (`src/params.rs`):** `low_boost` (loaded 10kΩ), `low_atten` (100kΩ steep Audio/Log), and `high_boost` (10kΩ Audio/Log) use Audio/Logarithmic pot tapers; `bandwidth` and `high_atten` use Linear tapers.
  - **Analog Stage (`src/dsp/analog_stage.rs`):** Triad HS-56 Input Transformer -> Passive EQ (bypassed only when `eq_in == false`) -> 1:2 Interstage Transformer -> 12AX7/12AU7 Push-Pull Tube Makeup (+20 dB insertion loss recovery + `+1.1 dB` UAD unity-plus offset) -> Cinemag S-217D Output Transformer -> single `3.5 Hz` 1st-order subsonic/DC blocker -> `output_trim`.
  - **Click-Free Switching:** `10ms` equal-power crossfades when toggling `eq_in`, `power`, or stepped rotary switches.
- **GUI Non-Negotiables (`src/editor.rs`):**
  - **QIVI Suite Modern Dark UI (Resizable `900 : 390` Virtual Coordinate System):** Aspect-ratio-locked resizable `nih_plug_egui` window (`900 x 390` default, persisted via `EguiState`, scale clamped `0.75x` [`675 x 292`] to `1.75x` [`1575 x 682`] with bottom-right resize grip & double-click `100%` snap), pure HiDPI vector rendering scaled by `s = width / 900.0`, and zero per-frame texture allocations.
  - **Symmetrical 6-Column / 4-over-3 EQP-1A Layout:** Match `QIVI Frequency` color tokens (`#070911` canvas with `#111626` grid lines, `#0B0E17` header/footer bars with `#1B2236` borders, single `#0D111D` dark-glass main card with `#1E273D` border and `1.5px` `#42C8FF` cyan top accent bar without vertical dividers, `#1E2A42` `LOW FREQUENCY`/`HIGH FREQUENCY` brackets, `#42C8FF` electric cyan accents, `#F2C249` warm gold `FreeTec` title, `#F1F5F9` primary text, `#7A86A1` muted slate sub-labels). Four custom widgets: Continuous QIVI Arc Knobs, Stepped Rotary Selectors (`CPS`, `KCS`, `ATTEN SEL`) with clickable radial labels, Vertical `IN / OUT` Toggle Switch, and `jewel_level`-driven Ruby Pilot Jewel Lamp (`#FF3B4E` / `#E11D48`).
  - Use `painter.layout_no_wrap` for all typography so Windows and macOS font metrics match identically at every scale factor.

## 3. Post-Gate Verification & State Logging
At the end of every prompt:
1. Run `cargo check` (and `cargo test` if DSP/math changed) and fix ALL errors/warnings before finishing.
2. Create or update `PROGRESS.md` in the project root summarizing:
   - Completed Gates
   - Key files & public structs created
   - Verification status (`cargo check` / `cargo test` output)

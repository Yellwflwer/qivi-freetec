# Building & Installing QIVI FreeTec VST3

## Prerequisites
- Rust toolchain (`rustup` + `cargo`, Edition 2021)
- On macOS: Xcode Command Line Tools (`xcode-select --install`)

## Windows (`x86_64`)

1. Build and bundle the release VST3 & CLAP plugins:
   ```powershell
   cargo xtask bundle pultec_eqp1a --release
   ```
   The bundled plugins are written to `target\bundled\QIVI FreeTec.vst3` and `target\bundled\QIVI FreeTec.clap` (configured via `bundler.toml`).

2. Install into the system VST3 directory:
   ```powershell
   Copy-Item -Recurse -Force "target\bundled\QIVI FreeTec.vst3" "C:\Program Files\Common Files\VST3\"
   ```

## macOS Universal Binary (`aarch64-apple-darwin` + `x86_64-apple-darwin`)

1. Install both macOS Rust targets:
   ```bash
   rustup target add aarch64-apple-darwin x86_64-apple-darwin
   ```

2. Build and bundle the universal VST3 & CLAP plugins via `nih_plug_xtask`:
   ```bash
   cargo xtask bundle-universal pultec_eqp1a --release
   ```

3. Ad-hoc sign the `.vst3` bundle (required on Apple Silicon so DAWs load the binary without Gatekeeper rejection):
   ```bash
   codesign --force --deep --sign - "target/bundled/QIVI FreeTec.vst3"
   ```

4. Install into your user VST3 directory:
   ```bash
   mkdir -p ~/Library/Audio/Plug-Ins/VST3
   cp -R "target/bundled/QIVI FreeTec.vst3" ~/Library/Audio/Plug-Ins/VST3/
   codesign --force --deep --sign - ~/Library/Audio/Plug-Ins/VST3/"QIVI FreeTec.vst3"
   ```

## DSP Calibration CLI
Run the standalone frequency-sweep and THD measurement tool for PluginDoctor comparison:
```bash
cargo run --release --bin calibrate
```

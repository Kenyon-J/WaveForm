# WaveForm

**Real-time 0D thermodynamic and 1D acoustic waveguide multi-architecture engine & exhaust simulator written in Rust.**

WaveForm synthesises internal-combustion engine and exhaust acoustics directly from first-principles physics — no audio samples or looping wavetables. Each cylinder solves crank-angle thermodynamics, unsteady port gas-column momentum, and bidirectional 1D intake and exhaust pressure waves at ≥96 kHz oversampling on a lock-free, zero-allocation audio thread.

---

## Features

* **23 Factory Engines + Custom Engine Builder:**
  * **Bikes & Rotaries:** 250cc 2-Stroke GP, Ducati L-Twin, Mazda 13B Rotary
  * **Inline:** GR Yaris I3, S2000 I4, VW TDI PD I4, Audi I5, BMW B58 I6, BMW M57 Diesel I6, Cummins 6BT I6
  * **V6 & Boxer:** Subaru EJ257, 60° Even-Fire V6, 90° Odd-Fire V6, Nissan VQ37VHR, Porsche Boxer-6
  * **V8, V10 & V12:** Cross-Plane V8, BMW S65 V8, AMG M177 V8, Flat-Plane V8, Scania DC16 V8, Detroit 8V71 2-Stroke Diesel, Lexus LFA V10, Ferrari V12
  * **Custom Builder:** Configure 1–12 cylinders (or 1–4 rotors), 4-stroke / 2-stroke / diesel / rotary cycles, bank angles, firing orders, bore/stroke, redlines up to 19,000 RPM, and blueprints (including 4-Rotor and 3.0L F1 V10).
* **1D Acoustic Waveguide Exhaust, Cam & Header Tuning:**
  * Bidirectional 1D intake runners and exhaust primaries with emergent scavenging and backpressure feedback into cylinder volumetric efficiency.
  * `4-1 EL`, `4-2-1 Tri-Y`, and `UEL` headers, X-Pipe / H-Pipe / True Dual / Single-Collector routing, Straight-Pipe / Sport / Touring / Valved silencers, Mild Steel / Stainless / Titanium / Inconel metallurgy, catalytic converter, tunable quarter-wave J-pipe Helmholtz drone canceller (with click-to-tune directly on the live FFT!), and external screamer pipe.
  * Live Camshaft Duration & Lobe Separation Angle (LSA) tuning (`Stock`, `Street`, `Stage 2`, `Race Chop`) with emergent overlap idle lope and dyno torque curve shifting.
  * Naturally aspirated, turbocharged (spool, BOV, anti-lag), and supercharged induction, ITB vs plenum intake, straight-cut gearbox whine, and diesel Jake brake.
* **Acoustic Tuning Advisor & 0°–720° Gas-Exchange Analyser:**
  * Computes ideal intake runner length, exhaust primary length, and X/H-pipe crossover location from live acoustic wave speeds for any target RPM, with one-click apply.
  * GT-Power–style **Gas Exchange (`0°–720°`)** plot overlaying live 1D intake port pressure, 1D exhaust port pressure, zoomed cylinder pressure, and valve lift (`EVO–EVC`, `IVO–IVC`) — highlighting overlap scavenging vs exhaust reversion, late-IVC ram-charging vs blowback, backpressure (`kPa`), and trapped VE (`%`).
* **Motorsport Instrumentation, NVH Suite & BeamNG Sim Telemetry Bridge:**
  * Triggered Oscilloscope, Logarithmic FFT Spectrum (with real `.wav` Welch overlay and click-to-tune J-pipe notch), Time-Frequency Waterfall Spectrogram, Campbell Order-Tracking Waterfall, Live `P–θ` / `P–V` Cylinder Indicator Diagram, and Chassis Dyno (`Nm / hp`, `lb-ft / hp`, `Nm / kW` with Dynojet-style `SF 0 / SF 3 / SF 5` smoothing).
  * **UDP Sim Telemetry Bridge (opt-in, off by default):** Drive WaveForm live from **BeamNG.drive OutGauge** (enable in BeamNG: *Options → Other → OutGauge Support*, IP `127.0.0.1`, Port `4444`) or generic JSON/key-value UDP packets on loopback (`127.0.0.1`) for real-time RPM, throttle, load, overrun crackles, and gear telemetry.
* **Studio & Recording Tools:**
  * One-click 16-bit stereo PCM `.wav` recording, human-readable `.wfpreset` save/load, instant A/B Hardware Snapshot Compare, automated Dyno Pull, 6-Speed Pull, Doppler Fly-By pass, and per-cylinder fault injection.

---

## Download Prebuilt Binaries

Prebuilt binaries for **Windows (`.exe`)**, **Linux (`.AppImage`)**, and **macOS Apple Silicon (`.dmg`)** are published on the [GitHub Releases](https://github.com/Kenyon-J/WaveForm/releases) page:

* **Windows:** Download `WaveForm-x86_64-windows.exe` and double-click to run.
* **Linux:** Download `WaveForm-x86_64.AppImage`, make it executable (`chmod +x WaveForm-x86_64.AppImage`), and run it.
* **macOS (Apple Silicon):** Download `WaveForm-aarch64-macos.dmg`, drag `WaveForm.app` to Applications, and launch *(unsigned build: right-click → Open on first launch, or run `xattr -dr com.apple.quarantine /Applications/WaveForm.app`)*.

> **Where are presets and recordings saved?**
> * When running a standalone `.exe`, `.AppImage`, or `.app`, presets and `.wav` recordings are stored in your user data directory:
>   * **Linux:** `~/.local/share/waveform/{presets,recordings}` (or `$XDG_DATA_HOME/waveform/`)
>   * **Windows:** `%APPDATA%\WaveForm\{presets,recordings}`
>   * **macOS:** `~/Library/Application Support/WaveForm/{presets,recordings}`
> * When running from a local source checkout via `cargo run --release`, they are saved to `./presets/` and `./recordings/` inside the repository folder.

---

## Building from Source

> [!IMPORTANT]
> Always run WaveForm with `--release`. Real-time ≥96 kHz waveguide synthesis requires release optimisations to avoid audio buffer underruns.

### Prerequisites

* [Rust toolchain](https://rustup.rs/) (stable, edition 2021)
* **Linux system libraries** (ALSA audio + X11/Wayland/OpenGL headers for `cpal` and `eframe`):
  * **Ubuntu / Debian:**
    ```bash
    sudo apt-get update && sudo apt-get install -y \
      pkg-config libasound2-dev libxcb-render0-dev libxcb-shape0-dev \
      libxcb-xfixes0-dev libxkbcommon-dev libgtk-3-dev libgl1-mesa-dev
    ```
  * **Fedora:**
    ```bash
    sudo dnf install -y pkg-config alsa-lib-devel libxcb-devel libxkbcommon-devel gtk3-devel mesa-libGL-devel
    ```
  * **Arch Linux:**
    ```bash
    sudo pacman -S --needed pkgconf alsa-lib libxcb libxkbcommon gtk3 mesa
    ```
* **Windows / macOS:** Standard Rust toolchain (with MSVC Build Tools on Windows or Xcode Command Line Tools on macOS) builds out of the box.

### Run

```bash
git clone https://github.com/Kenyon-J/WaveForm.git
cd WaveForm
cargo run --release
```

---

## Keyboard Shortcuts

| Key | Action |
| --- | --- |
| `1` – `4` | Switch tabs (`Engine`, `Exhaust`, `Custom`, `Studio`) |
| `Space` | Hold for momentary Wide-Open Throttle (WOT) blip |
| `↑` / `↓` | Increase / decrease throttle pedal by 5% |
| `Esc` | Cut throttle to 0% |
| `I` | Hold starter motor to crank engine |
| `K` | Toggle ignition key on / off |
| `L` | Toggle Launch Control |
| `J` | Toggle Jake Brake (diesel engines) |
| `P` | Trigger automated Chassis Dyno Pull |
| `F` | Trigger Doppler Fly-By pass |
| `U` / `D` | Upshift / Downshift (in 6-Speed Pull mode) |
| `R` | Start / stop 16-bit stereo `.wav` recording |
| `Tab` | Instant A/B Hardware Snapshot toggle |

---

## Architecture Overview

```text
src/
├── main.rs            # Entry point launching the native eframe desktop UI
├── lib.rs             # Crate root exposing engine, waveguide, audio, presets, sim_bridge, and ui
├── engine/            # 0D Wiebe cylinder thermodynamics, cam/intake runners, crank kinematics, tuning advisor
├── waveguide/         # 1D acoustic exhaust waveguides, junctions, silencers, turbo/supercharger & acoustics
├── audio/             # Lock-free rtrb DSP thread, >=96 kHz oversampling, cpal output, telemetry bridge
├── presets.rs         # Streaming 16-bit PCM .wav writer, .wfpreset persistence, Welch FFT reference loader
├── sim_bridge.rs      # Opt-in loopback UDP listener (BeamNG OutGauge & JSON/key-value telemetry)
└── ui/                # Motorsport dark egui cockpit, tabs, scope, FFT, waterfall, Campbell, Gas Exch, P-V, dyno
```

### Development Checks

```bash
cargo fmt --all -- --check
cargo clippy --all-targets --all-features -- -D warnings
cargo test --release
```

To run the full signal-chain acoustic diagnostic suite:

```bash
cargo test --release -- --ignored --nocapture
```

---

## Disclaimer

All manufacturer, engine, and vehicle names referenced in presets and benchmarks are trademarks of their respective owners and are used solely for educational, acoustic, and mechanical engineering reference. WaveForm is an independent project and is not affiliated with or endorsed by any manufacturer.

## Licence

Licensed under the [MIT License](LICENSE) — free to use, modify, and distribute with credit to **Joshua Kenyon**.

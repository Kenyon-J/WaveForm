//! Phase 4 Persistence & Audio Capture:
//! - Streaming 16-bit Stereo PCM `.wav` Recorder (fed from the lock-free `rtrb` audio tap on the UI thread)
//! - Zero-dependency, human-readable `.wfpreset` Save / Load store for full engine, custom builder, and exhaust rigs.

use std::fs::{self, File};
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::audio::{ControlParams, EnvironmentPreset};
use crate::engine::{
    CustomCrankSchedule, CustomEngineConfig, CustomLayout, CylinderFault, EngineMode, FuelCycle,
    GearboxType, InductionType, IntakeType, LoadMode, MAX_CYLINDERS,
};
use crate::waveguide::{CrossoverType, ExhaustMaterial, HeaderPreset, MicPosition, MufflerType};

/// Summary returned when a live `.wav` recording session finishes.
#[derive(Debug, Clone)]
pub struct WavRecordingSummary {
    pub path: PathBuf,
    pub frames_written: u64,
    pub duration_sec: f64,
    pub sample_rate: u32,
}

/// Streaming 16-bit Stereo PCM `.wav` file writer.
///
/// Designed to run strictly off the real-time audio thread (UI thread drains a lock-free
/// `rtrb::Consumer<(f32, f32)>` into `write_frames`). Finalizes RIFF/data byte lengths on
/// `finish()` or `Drop` so recordings are always valid `.wav` files.
pub struct WavRecorder {
    writer: Option<BufWriter<File>>,
    path: PathBuf,
    sample_rate: u32,
    frames_written: u64,
    peak_level: f32,
}

impl WavRecorder {
    /// Opens a new `.wav` file inside `output_dir` with a sanitized engine tag + timestamp.
    pub fn start(output_dir: &Path, engine_tag: &str, sample_rate: u32) -> Result<Self, String> {
        fs::create_dir_all(output_dir).map_err(|e| {
            format!(
                "Could not create recordings directory '{}': {e}",
                output_dir.display()
            )
        })?;

        let slug = sanitize_slug(engine_tag);
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);

        let mut path = output_dir.join(format!("waveform_{slug}_{stamp}.wav"));
        let mut suffix = 1u32;
        while path.exists() {
            path = output_dir.join(format!("waveform_{slug}_{stamp}_{suffix}.wav"));
            suffix += 1;
        }

        let file = File::create(&path)
            .map_err(|e| format!("Could not create WAV file '{}': {e}", path.display()))?;
        let mut writer = BufWriter::with_capacity(64 * 1024, file);
        write_wav_header(&mut writer, sample_rate, 0)
            .map_err(|e| format!("Failed writing WAV header: {e}"))?;

        Ok(Self {
            writer: Some(writer),
            path,
            sample_rate,
            frames_written: 0,
            peak_level: 0.0,
        })
    }

    /// Appends stereo float frames `[-1.0, 1.0]` as 16-bit signed little-endian PCM.
    pub fn write_frames(&mut self, frames: &[(f32, f32)]) -> Result<(), String> {
        let Some(writer) = self.writer.as_mut() else {
            return Ok(());
        };
        let mut buf = [0u8; 4];
        for &(l, r) in frames {
            let lc = if l.is_finite() {
                l.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            let rc = if r.is_finite() {
                r.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            self.peak_level = self.peak_level.max(lc.abs()).max(rc.abs());
            let li = (lc * 32767.0).round() as i16;
            let ri = (rc * 32767.0).round() as i16;
            buf[0..2].copy_from_slice(&li.to_le_bytes());
            buf[2..4].copy_from_slice(&ri.to_le_bytes());
            writer
                .write_all(&buf)
                .map_err(|e| format!("WAV write error: {e}"))?;
        }
        self.frames_written += frames.len() as u64;
        Ok(())
    }

    #[inline]
    pub fn elapsed_seconds(&self) -> f64 {
        self.frames_written as f64 / (self.sample_rate.max(1) as f64)
    }

    #[inline]
    pub fn peak_level(&self) -> f32 {
        self.peak_level
    }

    #[inline]
    pub fn path(&self) -> &Path {
        &self.path
    }

    fn finalize_inner(&mut self) -> Result<WavRecordingSummary, String> {
        if let Some(mut writer) = self.writer.take() {
            writer
                .flush()
                .map_err(|e| format!("Failed flushing WAV stream: {e}"))?;
            let data_bytes = (self.frames_written * 4).min(u32::MAX as u64 - 36) as u32;
            let mut file = writer
                .into_inner()
                .map_err(|e| format!("Failed finalising WAV file: {e}"))?;
            file.seek(SeekFrom::Start(0))
                .map_err(|e| format!("Failed seeking WAV header: {e}"))?;
            write_wav_header(&mut file, self.sample_rate, data_bytes)
                .map_err(|e| format!("Failed patching WAV header: {e}"))?;
            file.flush()
                .map_err(|e| format!("Failed final WAV flush: {e}"))?;
        }
        Ok(WavRecordingSummary {
            path: self.path.clone(),
            frames_written: self.frames_written,
            duration_sec: self.elapsed_seconds(),
            sample_rate: self.sample_rate,
        })
    }

    /// Finalizes the RIFF/data headers and returns recording metadata.
    pub fn finish(mut self) -> Result<WavRecordingSummary, String> {
        self.finalize_inner()
    }
}

impl Drop for WavRecorder {
    fn drop(&mut self) {
        let _ = self.finalize_inner();
    }
}

fn write_wav_header<W: Write>(w: &mut W, sample_rate: u32, data_bytes: u32) -> std::io::Result<()> {
    let channels: u16 = 2;
    let bits_per_sample: u16 = 16;
    let block_align: u16 = channels * (bits_per_sample / 8);
    let byte_rate: u32 = sample_rate * (block_align as u32);
    let riff_size: u32 = 36u32.saturating_add(data_bytes);

    w.write_all(b"RIFF")?;
    w.write_all(&riff_size.to_le_bytes())?;
    w.write_all(b"WAVEfmt ")?;
    w.write_all(&16u32.to_le_bytes())?; // PCM fmt chunk size
    w.write_all(&1u16.to_le_bytes())?; // PCM format = 1
    w.write_all(&channels.to_le_bytes())?;
    w.write_all(&sample_rate.to_le_bytes())?;
    w.write_all(&byte_rate.to_le_bytes())?;
    w.write_all(&block_align.to_le_bytes())?;
    w.write_all(&bits_per_sample.to_le_bytes())?;
    w.write_all(b"data")?;
    w.write_all(&data_bytes.to_le_bytes())?;
    Ok(())
}

/// Entry representing a `.wfpreset` file stored on disk.
#[derive(Debug, Clone)]
pub struct SavedPresetEntry {
    pub name: String,
    pub path: PathBuf,
}

/// Returns the base directory for user presets and recordings.
///
/// Inside a source checkout (`Cargo.toml` in CWD), returns `None` so relative
/// `presets/` and `recordings/` folders are used. When launched as a standalone
/// `.AppImage`, `.exe`, or installed binary, uses the platform's standard user
/// data directory so saving works even from read-only or desktop-launcher CWDs.
fn standalone_data_dir() -> Option<PathBuf> {
    if Path::new("Cargo.toml").is_file() {
        return None;
    }

    #[cfg(target_os = "windows")]
    {
        if let Some(appdata) = std::env::var_os("APPDATA").filter(|v| !v.is_empty()) {
            return Some(PathBuf::from(appdata).join("WaveForm"));
        }
        if let Some(home) = std::env::var_os("USERPROFILE").filter(|v| !v.is_empty()) {
            return Some(PathBuf::from(home).join("WaveForm"));
        }
        None
    }

    #[cfg(target_os = "macos")]
    {
        std::env::var_os("HOME")
            .filter(|v| !v.is_empty())
            .map(|h| PathBuf::from(h).join("Library/Application Support/WaveForm"))
    }

    #[cfg(not(any(target_os = "windows", target_os = "macos")))]
    {
        if let Some(xdg) = std::env::var_os("XDG_DATA_HOME").filter(|v| !v.is_empty()) {
            return Some(PathBuf::from(xdg).join("waveform"));
        }
        std::env::var_os("HOME")
            .filter(|v| !v.is_empty())
            .map(|h| PathBuf::from(h).join(".local/share/waveform"))
    }
}

pub fn default_presets_dir() -> PathBuf {
    match standalone_data_dir() {
        Some(base) => base.join("presets"),
        None => PathBuf::from("presets"),
    }
}

pub fn default_recordings_dir() -> PathBuf {
    match standalone_data_dir() {
        Some(base) => base.join("recordings"),
        None => PathBuf::from("recordings"),
    }
}

/// Sanitizes an arbitrary preset or engine title into a safe lowercase filename stem.
pub fn sanitize_slug(raw: &str) -> String {
    let mut out = String::new();
    let mut prev_us = false;
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_us = false;
        } else if !prev_us && !out.is_empty() {
            out.push('_');
            prev_us = true;
        }
    }
    let trimmed = out.trim_matches('_');
    if trimmed.is_empty() {
        "preset".to_string()
    } else {
        trimmed.chars().take(48).collect()
    }
}

/// Serializes the full engine, custom builder, exhaust, and mic rig into a human-readable `.wfpreset`.
pub fn serialize_preset(name: &str, p: &ControlParams) -> String {
    let clean_name = name.trim().replace(['\r', '\n'], " ");
    let c = p.custom_engine.sanitized();
    let faults_str: Vec<&'static str> = p.cyl_faults.iter().map(|&f| fault_to_str(f)).collect();

    format!(
        "# WaveForm Simulator Preset v1\n\
         name = {clean_name}\n\
         engine_mode = {}\n\
         load_mode = {}\n\
         gearbox = {}\n\
         manual_shift_only = {}\n\
         induction = {}\n\
         intake_type = {}\n\
         header_preset = {}\n\
         crossover = {}\n\
         muffler = {}\n\
         material = {}\n\
         mic_position = {}\n\
         environment = {}\n\
         cat_enabled = {}\n\
         resonator_enabled = {}\n\
         intake_plenum_enabled = {}\n\
         screamer_pipe_enabled = {}\n\
         straight_cut_gearbox = {}\n\
         launch_control_enabled = {}\n\
         jake_brake_enabled = {}\n\
         intake_runner_len_m = {:.4}\n\
         primary_length_m = {:.4}\n\
         crossover_pos = {:.4}\n\
         tailpipe_length_m = {:.4}\n\
         j_pipe_target_hz = {:.2}\n\
         cam_duration_offset_deg = {:.2}\n\
         cam_lsa_offset_deg = {:.2}\n\
         master_gain = {:.4}\n\
         target_rpm = {:.1}\n\
         cyl_faults = {}\n\
         custom.layout = {}\n\
         custom.fuel_cycle = {}\n\
         custom.crank = {}\n\
         custom.num_cylinders = {}\n\
         custom.odd_fire_offset_deg = {:.2}\n\
         custom.bore_mm = {:.2}\n\
         custom.stroke_mm = {:.2}\n\
         custom.compression_ratio = {:.2}\n\
         custom.idle_rpm = {:.1}\n\
         custom.redline_rpm = {:.1}\n\
         custom.cam_profile = {:.4}\n\
         custom.flywheel_scale = {:.4}\n\
         custom.vtec_enabled = {}\n\
         custom.vtec_rpm = {:.1}\n\
         custom.single_midpipe = {}\n\
         custom.curb_mass_kg = {:.1}\n",
        engine_mode_to_str(p.engine_mode),
        load_mode_to_str(p.load_mode),
        gearbox_to_str(p.gearbox),
        p.manual_shift_only,
        induction_to_str(p.induction),
        intake_to_str(p.intake_type),
        header_to_str(p.header_preset),
        crossover_to_str(p.crossover),
        muffler_to_str(p.muffler),
        material_to_str(p.material),
        mic_to_str(p.mic_position),
        env_to_str(p.environment),
        p.cat_enabled,
        p.resonator_enabled,
        p.intake_plenum_enabled,
        p.screamer_pipe_enabled,
        p.straight_cut_gearbox,
        p.launch_control_enabled,
        p.jake_brake_enabled,
        p.intake_runner_len_m,
        p.primary_length_m,
        p.crossover_pos,
        p.tailpipe_length_m,
        p.j_pipe_target_hz,
        p.cam_duration_offset_deg,
        p.cam_lsa_offset_deg,
        p.master_gain,
        p.target_rpm,
        faults_str.join(","),
        layout_to_str(c.layout),
        cycle_to_str(c.fuel_cycle),
        crank_to_str(c.crank),
        c.num_cylinders,
        c.odd_fire_offset_deg,
        c.bore_mm,
        c.stroke_mm,
        c.compression_ratio,
        c.idle_rpm,
        c.redline_rpm,
        c.cam_profile,
        c.flywheel_scale,
        c.vtec_enabled,
        c.vtec_rpm,
        c.single_midpipe,
        c.curb_mass_kg,
    )
}

/// Deserializes a `.wfpreset` string into `(preset_name, ControlParams)`.
/// Unknown keys are safely ignored for forward compatibility.
pub fn deserialize_preset(text: &str) -> Result<(String, ControlParams), String> {
    let mut name = String::new();
    let mut p = ControlParams::default();
    let mut c = CustomEngineConfig::default();
    let mut saw_any_key = false;
    let parse_f32 = |s: &str| s.parse::<f32>().ok().filter(|v| v.is_finite());

    for raw_line in text.lines() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let key = k.trim();
        let val = v.trim();
        saw_any_key = true;

        match key {
            "name" => name = val.to_string(),
            "engine_mode" => {
                if let Some(m) = str_to_engine_mode(val) {
                    p.engine_mode = m;
                }
            }
            "load_mode" => {
                if let Some(lm) = str_to_load_mode(val) {
                    p.load_mode = lm;
                }
            }
            "gearbox" => {
                if let Some(g) = str_to_gearbox(val) {
                    p.gearbox = g;
                }
            }
            "manual_shift_only" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.manual_shift_only = b;
                }
            }
            "induction" => {
                if let Some(i) = str_to_induction(val) {
                    p.induction = i;
                }
            }
            "intake_type" => {
                if let Some(i) = str_to_intake(val) {
                    p.intake_type = i;
                }
            }
            "header_preset" => {
                if let Some(h) = str_to_header(val) {
                    p.header_preset = h;
                }
            }
            "crossover" => {
                if let Some(x) = str_to_crossover(val) {
                    p.crossover = x;
                }
            }
            "muffler" => {
                if let Some(m) = str_to_muffler(val) {
                    p.muffler = m;
                }
            }
            "material" => {
                if let Some(m) = str_to_material(val) {
                    p.material = m;
                }
            }
            "mic_position" => {
                if let Some(m) = str_to_mic(val) {
                    p.mic_position = m;
                }
            }
            "environment" => {
                if let Some(e) = str_to_env(val) {
                    p.environment = e;
                }
            }
            "cat_enabled" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.cat_enabled = b;
                }
            }
            "resonator_enabled" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.resonator_enabled = b;
                }
            }
            "intake_plenum_enabled" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.intake_plenum_enabled = b;
                }
            }
            "screamer_pipe_enabled" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.screamer_pipe_enabled = b;
                }
            }
            "straight_cut_gearbox" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.straight_cut_gearbox = b;
                }
            }
            "launch_control_enabled" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.launch_control_enabled = b;
                }
            }
            "jake_brake_enabled" => {
                if let Ok(b) = val.parse::<bool>() {
                    p.jake_brake_enabled = b;
                }
            }
            "intake_runner_len_m" => {
                if let Some(x) = parse_f32(val) {
                    p.intake_runner_len_m = x.clamp(0.10, 0.65);
                }
            }
            "primary_length_m" => {
                if let Some(x) = parse_f32(val) {
                    p.primary_length_m = x.clamp(0.28, 1.10);
                }
            }
            "crossover_pos" => {
                if let Some(x) = parse_f32(val) {
                    p.crossover_pos = x.clamp(0.0, 1.0);
                }
            }
            "tailpipe_length_m" => {
                if let Some(x) = parse_f32(val) {
                    p.tailpipe_length_m = x.clamp(0.40, 2.80);
                }
            }
            "j_pipe_target_hz" => {
                if let Some(x) = parse_f32(val) {
                    p.j_pipe_target_hz = if x <= 10.0 { 0.0 } else { x.clamp(55.0, 380.0) };
                }
            }
            "cam_duration_offset_deg" => {
                if let Some(x) = parse_f32(val) {
                    p.cam_duration_offset_deg = x.clamp(-16.0, 36.0);
                }
            }
            "cam_lsa_offset_deg" => {
                if let Some(x) = parse_f32(val) {
                    p.cam_lsa_offset_deg = x.clamp(-8.0, 8.0);
                }
            }
            "master_gain" => {
                if let Some(x) = parse_f32(val) {
                    p.master_gain = x.clamp(0.0, 1.2);
                }
            }
            "target_rpm" => {
                if let Some(x) = parse_f32(val) {
                    p.target_rpm = x;
                }
            }
            "cyl_faults" => {
                for (idx, tok) in val.split(',').take(MAX_CYLINDERS).enumerate() {
                    if let Some(f) = str_to_fault(tok.trim()) {
                        p.cyl_faults[idx] = f;
                    }
                }
            }
            "custom.layout" => {
                if let Some(l) = str_to_layout(val) {
                    c.layout = l;
                }
            }
            "custom.fuel_cycle" => {
                if let Some(fc) = str_to_cycle(val) {
                    c.fuel_cycle = fc;
                }
            }
            "custom.crank" => {
                if let Some(cr) = str_to_crank(val) {
                    c.crank = cr;
                }
            }
            "custom.num_cylinders" => {
                if let Ok(n) = val.parse::<u8>() {
                    c.num_cylinders = n;
                }
            }
            "custom.odd_fire_offset_deg" => {
                if let Some(x) = parse_f32(val) {
                    c.odd_fire_offset_deg = x;
                }
            }
            "custom.bore_mm" => {
                if let Some(x) = parse_f32(val) {
                    c.bore_mm = x;
                }
            }
            "custom.stroke_mm" => {
                if let Some(x) = parse_f32(val) {
                    c.stroke_mm = x;
                }
            }
            "custom.compression_ratio" => {
                if let Some(x) = parse_f32(val) {
                    c.compression_ratio = x;
                }
            }
            "custom.idle_rpm" => {
                if let Some(x) = parse_f32(val) {
                    c.idle_rpm = x;
                }
            }
            "custom.redline_rpm" => {
                if let Some(x) = parse_f32(val) {
                    c.redline_rpm = x;
                }
            }
            "custom.cam_profile" => {
                if let Some(x) = parse_f32(val) {
                    c.cam_profile = x;
                }
            }
            "custom.flywheel_scale" => {
                if let Some(x) = parse_f32(val) {
                    c.flywheel_scale = x;
                }
            }
            "custom.vtec_enabled" => {
                if let Ok(b) = val.parse::<bool>() {
                    c.vtec_enabled = b;
                }
            }
            "custom.vtec_rpm" => {
                if let Some(x) = parse_f32(val) {
                    c.vtec_rpm = x;
                }
            }
            "custom.single_midpipe" => {
                if let Ok(b) = val.parse::<bool>() {
                    c.single_midpipe = b;
                }
            }
            "custom.curb_mass_kg" => {
                if let Some(x) = parse_f32(val) {
                    c.curb_mass_kg = x;
                }
            }
            _ => {}
        }
    }

    if !saw_any_key {
        return Err("Preset file contains no valid key=value entries".to_string());
    }

    p.custom_engine = c.sanitized();
    let spec = p.active_spec();
    p.target_rpm = p.target_rpm.clamp(spec.idle_rpm, spec.redline_rpm);
    p.ignition_on = true;
    p.hold_to_rev = false;
    p.hold_crank = false;
    p.throttle_pedal = 0.0;

    if name.is_empty() {
        name = p.engine_mode.short_label().to_string();
    }
    Ok((name, p))
}

/// Lists all saved `.wfpreset` files inside `dir`, sorted alphabetically by display name.
pub fn list_presets(dir: &Path) -> Vec<SavedPresetEntry> {
    let Ok(rd) = fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut entries = Vec::new();
    for entry in rd.flatten() {
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) != Some("wfpreset") {
            continue;
        }
        let fallback_name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("preset")
            .to_string();
        let name = fs::read_to_string(&path)
            .ok()
            .and_then(|txt| {
                txt.lines().find_map(|l| {
                    l.trim()
                        .split_once('=')
                        .filter(|(k, _)| k.trim() == "name")
                        .map(|(_, v)| v.trim().to_string())
                })
            })
            .filter(|n| !n.is_empty())
            .unwrap_or(fallback_name);
        entries.push(SavedPresetEntry { name, path });
    }
    entries.sort_by_key(|a| a.name.to_lowercase());
    entries
}

/// Saves `params` as `<slug>.wfpreset` inside `dir` (creating `dir` if needed).
pub fn save_preset_to_dir(
    dir: &Path,
    name: &str,
    params: &ControlParams,
) -> Result<PathBuf, String> {
    let trimmed = name.trim();
    if trimmed.is_empty() {
        return Err("Enter a preset name before saving".to_string());
    }
    fs::create_dir_all(dir).map_err(|e| {
        format!(
            "Could not create presets directory '{}': {e}",
            dir.display()
        )
    })?;
    let slug = sanitize_slug(trimmed);
    let path = dir.join(format!("{slug}.wfpreset"));
    let body = serialize_preset(trimmed, params);
    fs::write(&path, body)
        .map_err(|e| format!("Could not write preset '{}': {e}", path.display()))?;
    Ok(path)
}

/// Loads a `.wfpreset` file from disk.
pub fn load_preset_from_path(path: &Path) -> Result<(String, ControlParams), String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("Could not read preset '{}': {e}", path.display()))?;
    deserialize_preset(&text)
}

/// Deletes a saved `.wfpreset` file from disk.
pub fn delete_preset_file(path: &Path) -> Result<(), String> {
    fs::remove_file(path).map_err(|e| format!("Could not delete preset '{}': {e}", path.display()))
}

// --- Stable enum string mappings ---

fn engine_mode_to_str(m: EngineMode) -> &'static str {
    match m {
        EngineMode::Gp250TwoStroke => "Gp250TwoStroke",
        EngineMode::DucatiLTwin => "DucatiLTwin",
        EngineMode::Mazda13bRotary => "Mazda13bRotary",
        EngineMode::ToyotaGrYarisI3 => "ToyotaGrYarisI3",
        EngineMode::Inline4S2000 => "Inline4S2000",
        EngineMode::VwTdiPdI4 => "VwTdiPdI4",
        EngineMode::SubaruEj257 => "SubaruEj257",
        EngineMode::AudiInline5 => "AudiInline5",
        EngineMode::EvenFire60 => "EvenFire60",
        EngineMode::OddFire90 => "OddFire90",
        EngineMode::NissanVq37Vhr => "NissanVq37Vhr",
        EngineMode::Inline6B58 => "Inline6B58",
        EngineMode::BmwM57I6 => "BmwM57I6",
        EngineMode::Cummins6btI6 => "Cummins6btI6",
        EngineMode::Boxer6 => "Boxer6",
        EngineMode::CrossPlaneV8 => "CrossPlaneV8",
        EngineMode::BmwS65V8 => "BmwS65V8",
        EngineMode::AmgM177V8 => "AmgM177V8",
        EngineMode::FlatPlaneV8 => "FlatPlaneV8",
        EngineMode::ScaniaDc16V8 => "ScaniaDc16V8",
        EngineMode::Detroit8v71 => "Detroit8v71",
        EngineMode::LexusLfaV10 => "LexusLfaV10",
        EngineMode::FerrariV12 => "FerrariV12",
        EngineMode::Custom => "Custom",
    }
}

fn str_to_engine_mode(s: &str) -> Option<EngineMode> {
    Some(match s {
        "Gp250TwoStroke" => EngineMode::Gp250TwoStroke,
        "DucatiLTwin" => EngineMode::DucatiLTwin,
        "Mazda13bRotary" => EngineMode::Mazda13bRotary,
        "ToyotaGrYarisI3" => EngineMode::ToyotaGrYarisI3,
        "Inline4S2000" => EngineMode::Inline4S2000,
        "VwTdiPdI4" => EngineMode::VwTdiPdI4,
        "SubaruEj257" => EngineMode::SubaruEj257,
        "AudiInline5" => EngineMode::AudiInline5,
        "EvenFire60" => EngineMode::EvenFire60,
        "OddFire90" => EngineMode::OddFire90,
        "NissanVq37Vhr" => EngineMode::NissanVq37Vhr,
        "Inline6B58" => EngineMode::Inline6B58,
        "BmwM57I6" => EngineMode::BmwM57I6,
        "Cummins6btI6" => EngineMode::Cummins6btI6,
        "Boxer6" => EngineMode::Boxer6,
        "CrossPlaneV8" => EngineMode::CrossPlaneV8,
        "BmwS65V8" => EngineMode::BmwS65V8,
        "AmgM177V8" => EngineMode::AmgM177V8,
        "FlatPlaneV8" => EngineMode::FlatPlaneV8,
        "ScaniaDc16V8" => EngineMode::ScaniaDc16V8,
        "Detroit8v71" => EngineMode::Detroit8v71,
        "LexusLfaV10" => EngineMode::LexusLfaV10,
        "FerrariV12" => EngineMode::FerrariV12,
        "Custom" => EngineMode::Custom,
        _ => return None,
    })
}

fn load_mode_to_str(l: LoadMode) -> &'static str {
    match l {
        LoadMode::Neutral => "Neutral",
        LoadMode::SixSpeedPull => "SixSpeedPull",
        LoadMode::DynoHold => "DynoHold",
        LoadMode::DynoPull => "DynoPull",
        LoadMode::SimBridge => "SimBridge",
    }
}

fn str_to_load_mode(s: &str) -> Option<LoadMode> {
    Some(match s {
        "Neutral" => LoadMode::Neutral,
        "SixSpeedPull" => LoadMode::SixSpeedPull,
        "DynoHold" => LoadMode::DynoHold,
        "DynoPull" => LoadMode::DynoPull,
        "SimBridge" => LoadMode::SimBridge,
        _ => return None,
    })
}

fn gearbox_to_str(g: GearboxType) -> &'static str {
    match g {
        GearboxType::Manual => "Manual",
        GearboxType::Dct => "Dct",
        GearboxType::Auto => "Auto",
    }
}

fn str_to_gearbox(s: &str) -> Option<GearboxType> {
    Some(match s {
        "Manual" => GearboxType::Manual,
        "Dct" => GearboxType::Dct,
        "Auto" => GearboxType::Auto,
        _ => return None,
    })
}

fn induction_to_str(i: InductionType) -> &'static str {
    match i {
        InductionType::NaturallyAspirated => "NaturallyAspirated",
        InductionType::SingleTurbo => "SingleTurbo",
        InductionType::TwinTurbo => "TwinTurbo",
        InductionType::Supercharger => "Supercharger",
    }
}

fn str_to_induction(s: &str) -> Option<InductionType> {
    Some(match s {
        "NaturallyAspirated" => InductionType::NaturallyAspirated,
        "SingleTurbo" => InductionType::SingleTurbo,
        "TwinTurbo" => InductionType::TwinTurbo,
        "Supercharger" => InductionType::Supercharger,
        _ => return None,
    })
}

fn intake_to_str(i: IntakeType) -> &'static str {
    match i {
        IntakeType::StockAirbox => "StockAirbox",
        IntakeType::ConeFilter => "ConeFilter",
        IntakeType::ColdAirIntake => "ColdAirIntake",
        IntakeType::ItbCarbonPlenum => "ItbCarbonPlenum",
        IntakeType::OpenItbs => "OpenItbs",
    }
}

fn str_to_intake(s: &str) -> Option<IntakeType> {
    Some(match s {
        "StockAirbox" => IntakeType::StockAirbox,
        "ConeFilter" => IntakeType::ConeFilter,
        "ColdAirIntake" => IntakeType::ColdAirIntake,
        "ItbCarbonPlenum" => IntakeType::ItbCarbonPlenum,
        "OpenItbs" => IntakeType::OpenItbs,
        _ => return None,
    })
}

fn header_to_str(h: HeaderPreset) -> &'static str {
    match h {
        HeaderPreset::EqualLength => "EqualLength",
        HeaderPreset::TriY => "TriY",
        HeaderPreset::UnequalLength => "UnequalLength",
    }
}

fn str_to_header(s: &str) -> Option<HeaderPreset> {
    Some(match s {
        "EqualLength" => HeaderPreset::EqualLength,
        "TriY" => HeaderPreset::TriY,
        "UnequalLength" => HeaderPreset::UnequalLength,
        _ => return None,
    })
}

fn crossover_to_str(c: CrossoverType) -> &'static str {
    match c {
        CrossoverType::HPipe => "HPipe",
        CrossoverType::XPipe => "XPipe",
        CrossoverType::TrueDual => "TrueDual",
    }
}

fn str_to_crossover(s: &str) -> Option<CrossoverType> {
    Some(match s {
        "HPipe" => CrossoverType::HPipe,
        "XPipe" => CrossoverType::XPipe,
        "TrueDual" => CrossoverType::TrueDual,
        _ => return None,
    })
}

fn muffler_to_str(m: MufflerType) -> &'static str {
    match m {
        MufflerType::StraightPipe => "StraightPipe",
        MufflerType::Sport => "Sport",
        MufflerType::Touring => "Touring",
        MufflerType::Valved => "Valved",
    }
}

fn str_to_muffler(s: &str) -> Option<MufflerType> {
    Some(match s {
        "StraightPipe" => MufflerType::StraightPipe,
        "Sport" => MufflerType::Sport,
        "Touring" => MufflerType::Touring,
        "Valved" => MufflerType::Valved,
        _ => return None,
    })
}

fn material_to_str(m: ExhaustMaterial) -> &'static str {
    match m {
        ExhaustMaterial::MildSteel => "MildSteel",
        ExhaustMaterial::Stainless304 => "Stainless304",
        ExhaustMaterial::Titanium => "Titanium",
        ExhaustMaterial::Inconel => "Inconel",
    }
}

fn str_to_material(s: &str) -> Option<ExhaustMaterial> {
    Some(match s {
        "MildSteel" => ExhaustMaterial::MildSteel,
        "Stainless304" => ExhaustMaterial::Stainless304,
        "Titanium" => ExhaustMaterial::Titanium,
        "Inconel" => ExhaustMaterial::Inconel,
        _ => return None,
    })
}

fn mic_to_str(m: MicPosition) -> &'static str {
    match m {
        MicPosition::Tailpipe => "Tailpipe",
        MicPosition::CabinBlend => "CabinBlend",
        MicPosition::EngineBayIntake => "EngineBayIntake",
    }
}

fn str_to_mic(s: &str) -> Option<MicPosition> {
    Some(match s {
        "Tailpipe" => MicPosition::Tailpipe,
        "CabinBlend" => MicPosition::CabinBlend,
        "EngineBayIntake" => MicPosition::EngineBayIntake,
        _ => return None,
    })
}

fn env_to_str(e: EnvironmentPreset) -> &'static str {
    match e {
        EnvironmentPreset::DryMic => "DryMic",
        EnvironmentPreset::TarmacOutdoor => "TarmacOutdoor",
        EnvironmentPreset::DynoBay => "DynoBay",
    }
}

fn str_to_env(s: &str) -> Option<EnvironmentPreset> {
    Some(match s {
        "DryMic" => EnvironmentPreset::DryMic,
        "TarmacOutdoor" => EnvironmentPreset::TarmacOutdoor,
        "DynoBay" => EnvironmentPreset::DynoBay,
        _ => return None,
    })
}

fn fault_to_str(f: CylinderFault) -> &'static str {
    match f {
        CylinderFault::Healthy => "Healthy",
        CylinderFault::NoSpark => "NoSpark",
        CylinderFault::LowCompression => "LowCompression",
    }
}

fn str_to_fault(s: &str) -> Option<CylinderFault> {
    Some(match s {
        "Healthy" => CylinderFault::Healthy,
        "NoSpark" => CylinderFault::NoSpark,
        "LowCompression" => CylinderFault::LowCompression,
        _ => return None,
    })
}

fn layout_to_str(l: CustomLayout) -> &'static str {
    match l {
        CustomLayout::Inline => "Inline",
        CustomLayout::Vee => "Vee",
        CustomLayout::FlatBoxer => "FlatBoxer",
        CustomLayout::WankelRotary => "WankelRotary",
    }
}

fn str_to_layout(s: &str) -> Option<CustomLayout> {
    Some(match s {
        "Inline" => CustomLayout::Inline,
        "Vee" => CustomLayout::Vee,
        "FlatBoxer" => CustomLayout::FlatBoxer,
        "WankelRotary" => CustomLayout::WankelRotary,
        _ => return None,
    })
}

fn cycle_to_str(c: FuelCycle) -> &'static str {
    match c {
        FuelCycle::Petrol => "Petrol",
        FuelCycle::Diesel => "Diesel",
        FuelCycle::TwoStroke => "TwoStroke",
        FuelCycle::TwoStrokeDiesel => "TwoStrokeDiesel",
        FuelCycle::Rotary => "Rotary",
    }
}

fn str_to_cycle(s: &str) -> Option<FuelCycle> {
    Some(match s {
        "Petrol" => FuelCycle::Petrol,
        "Diesel" => FuelCycle::Diesel,
        "TwoStroke" => FuelCycle::TwoStroke,
        "TwoStrokeDiesel" => FuelCycle::TwoStrokeDiesel,
        "Rotary" => FuelCycle::Rotary,
        _ => return None,
    })
}

fn crank_to_str(c: CustomCrankSchedule) -> &'static str {
    match c {
        CustomCrankSchedule::EvenFire => "EvenFire",
        CustomCrankSchedule::CrossPlane => "CrossPlane",
        CustomCrankSchedule::FlatPlane => "FlatPlane",
        CustomCrankSchedule::OddFire => "OddFire",
        CustomCrankSchedule::BigBang => "BigBang",
    }
}

fn str_to_crank(s: &str) -> Option<CustomCrankSchedule> {
    Some(match s {
        "EvenFire" => CustomCrankSchedule::EvenFire,
        "CrossPlane" => CustomCrankSchedule::CrossPlane,
        "FlatPlane" => CustomCrankSchedule::FlatPlane,
        "OddFire" => CustomCrankSchedule::OddFire,
        "BigBang" => CustomCrankSchedule::BigBang,
        _ => return None,
    })
}

/// Number of log-spaced spectral bins (`20 Hz..=5000 Hz`) stored for Reference WAV Overlay.
pub const REF_SPECTRUM_BINS: usize = 256;

/// Welch-averaged acoustic analysis of a reference `.wav` recording for live A/B overlay
/// on top of WaveForm's FFT Spectrum Analyser.
#[derive(Debug, Clone)]
pub struct ReferenceWavAnalysis {
    pub label: String,
    pub path: PathBuf,
    pub sample_rate: u32,
    pub duration_sec: f32,
    /// Log-spaced (`20 Hz..=5000 Hz`) smoothed magnitude spectrum in dB matching the live FFT scale.
    pub spectrum_db: Vec<f32>,
    /// Mean spectrum level (`dB`) across `30..4000 Hz` for optional RMS level-matched comparison.
    pub mean_db: f32,
    pub rms_dbfs: f32,
    pub crest_factor: f32,
    pub dominant_hz: f32,
    pub low500_pct: f32,
    pub mid_pct: f32,
    pub hi_1_4k_pct: f32,
}

/// Lists `.wav` files inside `recordings_dir`, newest/alphabetical first.
pub fn list_recordings(recordings_dir: &Path) -> Vec<PathBuf> {
    let Ok(rd) = fs::read_dir(recordings_dir) else {
        return Vec::new();
    };
    let mut files: Vec<PathBuf> = rd
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.extension()
                .and_then(|s| s.to_str())
                .map(|ext| ext.eq_ignore_ascii_case("wav"))
                .unwrap_or(false)
        })
        .collect();
    files.sort();
    files.reverse();
    files
}

/// Zero-dependency RIFF/WAVE reader & Welch-averaged FFT spectral analyser.
/// Supports 16-bit PCM, 24-bit PCM, 32-bit IEEE float, and `WAVE_FORMAT_EXTENSIBLE` (mono/stereo).
pub fn analyze_reference_wav(path: &Path) -> Result<ReferenceWavAnalysis, String> {
    let bytes = fs::read(path).map_err(|e| format!("Could not read '{}': {e}", path.display()))?;
    if bytes.len() < 44 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err("Not a valid RIFF/WAVE (.wav) file".to_string());
    }

    let mut pos = 12usize;
    let mut audio_fmt: u16 = 0;
    let mut channels: u16 = 0;
    let mut sample_rate: u32 = 0;
    let mut bits_per_sample: u16 = 0;
    let mut data_slice: Option<&[u8]> = None;

    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let chunk_len = u32::from_le_bytes(
            bytes[pos + 4..pos + 8]
                .try_into()
                .map_err(|_| "Truncated WAV chunk header".to_string())?,
        ) as usize;
        let body_start = pos + 8;
        let body_end = body_start.saturating_add(chunk_len).min(bytes.len());
        if id == b"fmt " && body_end - body_start >= 16 {
            let b = &bytes[body_start..body_end];
            audio_fmt = u16::from_le_bytes([b[0], b[1]]);
            channels = u16::from_le_bytes([b[2], b[3]]);
            sample_rate = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
            bits_per_sample = u16::from_le_bytes([b[14], b[15]]);
            if audio_fmt == 0xFFFE && b.len() >= 40 {
                // WAVE_FORMAT_EXTENSIBLE: subformat tag sits at bytes 24..26
                audio_fmt = u16::from_le_bytes([b[24], b[25]]);
            }
        } else if id == b"data" {
            data_slice = Some(&bytes[body_start..body_end]);
        }
        pos = body_start
            .saturating_add(chunk_len)
            .saturating_add(chunk_len & 1);
    }

    let raw = data_slice.ok_or_else(|| "WAV file has no data chunk".to_string())?;
    if channels == 0 || sample_rate < 8_000 {
        return Err(format!(
            "Unsupported WAV format ({channels} ch @ {sample_rate} Hz)"
        ));
    }
    let ch = channels as usize;
    let bytes_per_sample = (bits_per_sample / 8) as usize;
    if bytes_per_sample == 0 {
        return Err("Invalid WAV bit depth".to_string());
    }
    let frame_bytes = ch * bytes_per_sample;
    let total_frames = raw.len() / frame_bytes;
    if total_frames < 512 {
        return Err("WAV clip is too short (< 512 samples)".to_string());
    }
    // Cap analysis at first 15 seconds so huge files stay instantaneous on the UI thread
    let max_frames = total_frames.min((sample_rate as usize) * 15);
    let mut mono = Vec::with_capacity(max_frames);
    for f in 0..max_frames {
        let base = f * frame_bytes;
        let mut acc = 0.0f32;
        for c in 0..ch {
            let off = base + c * bytes_per_sample;
            let s = match (audio_fmt, bits_per_sample) {
                (1, 16) => i16::from_le_bytes([raw[off], raw[off + 1]]) as f32 / 32768.0,
                (1, 24) => {
                    let sign = if (raw[off + 2] & 0x80) != 0 {
                        0xFFu8
                    } else {
                        0x00u8
                    };
                    let v = i32::from_le_bytes([raw[off], raw[off + 1], raw[off + 2], sign]);
                    v as f32 / 8_388_608.0
                }
                (3, 32) => f32::from_le_bytes([raw[off], raw[off + 1], raw[off + 2], raw[off + 3]]),
                _ => {
                    return Err(format!(
                        "Unsupported WAV encoding (fmt={audio_fmt}, {bits_per_sample}-bit)"
                    ));
                }
            };
            acc += if s.is_finite() { s } else { 0.0 };
        }
        mono.push(acc / ch as f32);
    }

    // Remove DC offset and compute broadband RMS & Crest Factor
    let mean = mono.iter().map(|&x| x as f64).sum::<f64>() / mono.len() as f64;
    let mut sum_sq = 0.0f64;
    let mut peak = 0.0f32;
    for x in &mut mono {
        *x -= mean as f32;
        sum_sq += (*x as f64) * (*x as f64);
        peak = peak.max(x.abs());
    }
    let rms = (sum_sq / mono.len() as f64).sqrt() as f32;
    let rms_dbfs = 20.0 * rms.max(1e-6).log10();
    let crest_factor = if rms > 1e-6 { peak / rms } else { 0.0 };

    // Welch-averaged 4096-point Hann FFT (50% overlap) matching WaveForm's live Analyser scale
    let n = 4096usize;
    let mut planner = rustfft::FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(n);
    let hann: Vec<f32> = (0..n)
        .map(|i| {
            let ph = 2.0 * std::f32::consts::PI * (i as f32) / ((n - 1) as f32);
            0.5 * (1.0 - ph.cos())
        })
        .collect();
    let mut pwr_acc = vec![0.0f64; n / 2];
    let mut frames_averaged = 0usize;
    let hop = n / 2;
    let mut buf = vec![rustfft::num_complex::Complex::new(0.0f32, 0.0f32); n];
    let norm = 4.0 / (n as f32);

    let mut start = 0usize;
    loop {
        for i in 0..n {
            let s = mono.get(start + i).copied().unwrap_or(0.0);
            buf[i] = rustfft::num_complex::Complex::new(s * hann[i], 0.0);
        }
        fft.process(&mut buf);
        for (dst, c) in pwr_acc.iter_mut().zip(buf.iter().take(n / 2)) {
            let m = c.norm() * norm;
            *dst += (m as f64) * (m as f64);
        }
        frames_averaged += 1;
        if start + n >= mono.len() {
            break;
        }
        start += hop;
    }

    let bin_hz = sample_rate as f32 / n as f32;
    let mut lin_db = vec![-85.0f32; n / 2];
    let mut tot_e = 1e-18f64;
    let mut e_low500 = 0.0f64;
    let mut e_mid = 0.0f64;
    let mut e_hi = 0.0f64;
    let mut best_db = -90.0f32;
    let mut best_hz = 0.0f32;
    for (k, &p_sum) in pwr_acc.iter().enumerate().take(n / 2).skip(1) {
        let p_mean = p_sum / frames_averaged.max(1) as f64;
        let mag = p_mean.sqrt() as f32;
        let db = (20.0 * (mag + 1e-6).log10()).clamp(-85.0, 6.0);
        lin_db[k] = db;
        let f = k as f32 * bin_hz;
        if (25.0..=5000.0).contains(&f) && db > best_db {
            best_db = db;
            best_hz = f;
        }
        if (25.0..=5000.0).contains(&f) {
            tot_e += p_mean;
            if f < 500.0 {
                e_low500 += p_mean;
            } else if f < 1000.0 {
                e_mid += p_mean;
            } else if f <= 4000.0 {
                e_hi += p_mean;
            }
        }
    }

    // Resample onto 256 log-frequency bins (`20 Hz..=5000 Hz`) matching `draw_fft_spectrum`
    let f_min = 20.0f32;
    let f_max = 5000.0f32;
    let nyquist = sample_rate as f32 * 0.5;
    let log_min = f_min.ln();
    let log_span = (f_max.ln() - log_min).max(1e-5);
    let max_k = (n / 2 - 1) as f32;
    let mut spectrum_db = Vec::with_capacity(REF_SPECTRUM_BINS);
    let mut mean_acc = 0.0f32;
    let mut mean_cnt = 0usize;
    for col in 0..REF_SPECTRUM_BINS {
        let t = col as f32 / (REF_SPECTRUM_BINS - 1) as f32;
        let f = (log_min + t * log_span).exp();
        let db = if f >= nyquist {
            -85.0
        } else {
            let fk = (f / bin_hz).clamp(1.0, max_k - 1.0);
            let k0 = fk.floor() as usize;
            let k1 = (k0 + 1).min(n / 2 - 1);
            let frac = fk - k0 as f32;
            lin_db[k0] + frac * (lin_db[k1] - lin_db[k0])
        };
        spectrum_db.push(db);
        if (30.0..=4000.0).contains(&f) && f < nyquist {
            mean_acc += db;
            mean_cnt += 1;
        }
    }

    let label = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("reference.wav")
        .to_string();

    Ok(ReferenceWavAnalysis {
        label,
        path: path.to_path_buf(),
        sample_rate,
        duration_sec: total_frames as f32 / sample_rate as f32,
        spectrum_db,
        mean_db: mean_acc / mean_cnt.max(1) as f32,
        rms_dbfs,
        crest_factor,
        dominant_hz: best_hz,
        low500_pct: (100.0 * e_low500 / tot_e) as f32,
        mid_pct: (100.0 * e_mid / tot_e) as f32,
        hi_1_4k_pct: (100.0 * e_hi / tot_e) as f32,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::CustomBlueprint;

    #[test]
    fn preset_round_trip_preserves_custom_engine_and_hardware() {
        let mut p = ControlParams::default();
        p.apply_custom_blueprint(CustomBlueprint::F1V10);
        p.custom_engine.bore_mm = 94.5;
        p.custom_engine.stroke_mm = 43.2;
        p.custom_engine.vtec_enabled = true;
        p.custom_engine.vtec_rpm = 9_200.0;
        p.intake_type = IntakeType::OpenItbs;
        p.induction = InductionType::TwinTurbo;
        p.muffler = MufflerType::Valved;
        p.material = ExhaustMaterial::Inconel;
        p.mic_position = MicPosition::EngineBayIntake;
        p.screamer_pipe_enabled = true;
        p.straight_cut_gearbox = true;
        p.cyl_faults[2] = CylinderFault::NoSpark;
        p.cyl_faults[5] = CylinderFault::LowCompression;
        p.primary_length_m = 0.49;
        p.crossover_pos = 0.27;
        p.tailpipe_length_m = 0.88;
        p.master_gain = 0.91;

        let text = serialize_preset("F1 Screamer V10 TT", &p);
        let (loaded_name, loaded) = deserialize_preset(&text).expect("preset should parse");

        assert_eq!(loaded_name, "F1 Screamer V10 TT");
        assert_eq!(loaded.engine_mode, EngineMode::Custom);
        assert_eq!(loaded.custom_engine.layout, CustomLayout::Vee);
        assert_eq!(loaded.custom_engine.num_cylinders, 10);
        assert!((loaded.custom_engine.bore_mm - 94.5).abs() < 0.02);
        assert!((loaded.custom_engine.stroke_mm - 43.2).abs() < 0.02);
        assert!(loaded.custom_engine.vtec_enabled);
        assert_eq!(loaded.intake_type, IntakeType::OpenItbs);
        assert_eq!(loaded.induction, InductionType::TwinTurbo);
        assert_eq!(loaded.muffler, MufflerType::Valved);
        assert_eq!(loaded.material, ExhaustMaterial::Inconel);
        assert_eq!(loaded.mic_position, MicPosition::EngineBayIntake);
        assert!(loaded.screamer_pipe_enabled);
        assert!(loaded.straight_cut_gearbox);
        assert_eq!(loaded.cyl_faults[2], CylinderFault::NoSpark);
        assert_eq!(loaded.cyl_faults[5], CylinderFault::LowCompression);
        assert!((loaded.primary_length_m - 0.49).abs() < 1e-3);
        assert!((loaded.crossover_pos - 0.27).abs() < 1e-3);
        assert!((loaded.tailpipe_length_m - 0.88).abs() < 1e-3);
    }

    #[test]
    fn wav_recorder_writes_valid_16bit_stereo_riff_file() {
        let dir = std::env::temp_dir().join("waveform_phase4_test_wav");
        let _ = fs::remove_dir_all(&dir);
        let mut rec = WavRecorder::start(&dir, "787B 4-Rotor", 48_000).expect("start wav");
        let frames: Vec<(f32, f32)> = (0..480)
            .map(|i| {
                let ph = 2.0 * std::f32::consts::PI * 440.0 * (i as f32) / 48_000.0;
                (0.5 * ph.sin(), -0.5 * ph.sin())
            })
            .collect();
        rec.write_frames(&frames).expect("write frames");
        let summary = rec.finish().expect("finish wav");

        assert_eq!(summary.frames_written, 480);
        assert!((summary.duration_sec - 0.01).abs() < 1e-5);

        let bytes = fs::read(&summary.path).expect("read back wav");
        assert_eq!(&bytes[0..4], b"RIFF");
        assert_eq!(&bytes[8..12], b"WAVE");
        assert_eq!(&bytes[36..40], b"data");
        let data_len = u32::from_le_bytes(bytes[40..44].try_into().unwrap());
        assert_eq!(data_len, 480 * 4);
        assert_eq!(bytes.len(), 44 + 480 * 4);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn reference_wav_analyser_extracts_spectrum_peak_and_crest_factor() {
        let dir = std::env::temp_dir().join("waveform_ref_wav_analysis_test");
        let _ = fs::remove_dir_all(&dir);
        let mut rec = WavRecorder::start(&dir, "sine440", 48_000).expect("start wav");
        let frames: Vec<(f32, f32)> = (0..12_000)
            .map(|i| {
                let ph = 2.0 * std::f32::consts::PI * 440.0 * (i as f32) / 48_000.0;
                let s = 0.5 * ph.sin();
                (s, s)
            })
            .collect();
        rec.write_frames(&frames).expect("write frames");
        let summary = rec.finish().expect("finish wav");

        let analysis = analyze_reference_wav(&summary.path).expect("analyze ref wav");
        assert_eq!(analysis.sample_rate, 48_000);
        assert_eq!(analysis.spectrum_db.len(), REF_SPECTRUM_BINS);
        assert!(
            (analysis.dominant_hz - 440.0).abs() < 15.0,
            "Expected dominant peak near 440 Hz, got {:.1} Hz",
            analysis.dominant_hz
        );
        assert!(
            (analysis.crest_factor - std::f32::consts::SQRT_2).abs() < 0.08,
            "Pure sine crest factor should be ~1.414, got {:.3}",
            analysis.crest_factor
        );
        assert!(analysis.low500_pct > 90.0);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn deserialize_preset_rejects_nan_and_preserves_short_race_geometry() {
        let bad = "\
name=NaN Guard Test
intake_runner_len_m = NaN
primary_length_m = inf
tailpipe_length_m = -inf
master_gain = NaN
target_rpm = NaN
custom.redline_rpm = NaN
custom.bore_mm = inf
";
        let (nm, p) = deserialize_preset(bad).expect("NaN preset should fall back cleanly");
        assert_eq!(nm, "NaN Guard Test");
        assert!(p.intake_runner_len_m.is_finite());
        assert!(p.primary_length_m.is_finite());
        assert!(p.tailpipe_length_m.is_finite());
        assert!(p.master_gain.is_finite());
        assert!(p.target_rpm.is_finite());
        assert!(p.custom_engine.redline_rpm.is_finite());
        assert!(p.custom_engine.bore_mm.is_finite());

        // Short race geometry + Tri-Y header + cam tuning + explicit J-pipe notch
        let mut race = ControlParams::default();
        race.apply_custom_blueprint(CustomBlueprint::F1V10);
        race.header_preset = HeaderPreset::TriY;
        race.intake_runner_len_m = 0.12;
        race.primary_length_m = 0.30;
        race.tailpipe_length_m = 0.44;
        race.j_pipe_target_hz = 142.0;
        race.cam_duration_offset_deg = 22.0;
        race.cam_lsa_offset_deg = -4.5;
        let text = serialize_preset("F1 18.5k", &race);
        let (_, loaded) = deserialize_preset(&text).expect("round-trip race preset");
        assert_eq!(loaded.header_preset, HeaderPreset::TriY);
        assert!((loaded.intake_runner_len_m - 0.12).abs() < 1e-3);
        assert!((loaded.primary_length_m - 0.30).abs() < 1e-3);
        assert!((loaded.tailpipe_length_m - 0.44).abs() < 1e-3);
        assert!((loaded.j_pipe_target_hz - 142.0).abs() < 0.1);
        assert!((loaded.cam_duration_offset_deg - 22.0).abs() < 0.1);
        assert!((loaded.cam_lsa_offset_deg + 4.5).abs() < 0.1);
        assert!((loaded.custom_engine.redline_rpm - 18_500.0).abs() < 1.0);
    }
}

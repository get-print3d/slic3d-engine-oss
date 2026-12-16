//! `slic3d`: headless slicer CLI.
//!
//! Drop-in replacement for a headless C++ `slic3d` wrapper around libslic3r.
//! Contract:
//!
//! ```text
//! slic3d --stl model.stl --machine printer.json --process process.json \
//!        --filament filament.json --json-output result.json [--output out.gcode] [--verbose]
//! ```
//!
//! JSON output fields (must match the C++ wrapper exactly):
//! success, print_time_seconds, print_time_hours, print_time_formatted,
//! filament_used_mm, filament_used_g, filament_used_cm3, layer_count,
//! bounding_box{x,y,z}, gcode_path, warnings[], error.
//!
//! Multi-material (no counterpart in the C++ wrapper): `--stl` and `--filament`
//! may repeat; `--object-filament N` (once per object, in load order) assigns an
//! object to filament `N`, `--object-position X,Y` puts an object's centre at
//! `X,Y`, and `--set key=value` overrides a merged config key. A multi-filament
//! run adds `filament_used_mm_per_extruder` and `tool_changes` to the JSON.

use clap::Parser;
use std::path::PathBuf;

#[derive(Parser, Debug)]
#[command(name = "slic3d", version, about)]
struct Args {
    /// Model file (STL, 3MF, OBJ); repeat for more objects
    #[arg(long, required = true)]
    stl: Vec<PathBuf>,
    /// Machine (printer) profile JSON
    #[arg(long)]
    machine: PathBuf,
    /// Process (print settings) profile JSON
    #[arg(long)]
    process: PathBuf,
    /// Filament profile JSON; repeat for filaments 2, 3, ...
    #[arg(long, required = true)]
    filament: Vec<PathBuf>,
    /// Filament (1-based) of each object, in load order
    #[arg(long = "object-filament")]
    object_filament: Vec<i32>,
    /// Bed position `X,Y` of each object's centre, in load order
    #[arg(long = "object-position")]
    object_position: Vec<String>,
    /// `key=value` config override, applied over the merged profiles
    #[arg(long = "set")]
    set: Vec<String>,
    /// Where to write the result JSON
    #[arg(long = "json-output")]
    json_output: PathBuf,
    /// Optional G-code output path (kept when provided)
    #[arg(long)]
    output: Option<PathBuf>,
    #[arg(long)]
    verbose: bool,
}

#[derive(serde::Serialize, Default)]
struct Output {
    success: bool,
    print_time_seconds: f64,
    /// Whole-file time (model + prepare stage); additive, see `pipeline::Response`.
    total_time_seconds: f64,
    print_time_hours: f64,
    print_time_formatted: String,
    filament_used_mm: f64,
    filament_used_g: f64,
    filament_used_cm3: f64,
    layer_count: usize,
    bounding_box: BBox,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    filament_used_mm_per_extruder: Vec<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    tool_changes: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    gcode_path: Option<String>,
    warnings: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    error: Option<String>,
}

#[derive(serde::Serialize, Default)]
struct BBox {
    x: f64,
    y: f64,
    z: f64,
}

fn format_time(seconds: f64) -> String {
    let s = seconds.round() as u64;
    let (h, m, s) = (s / 3600, (s % 3600) / 60, s % 60);
    if h > 0 {
        format!("{h}h {m}m {s}s")
    } else if m > 0 {
        format!("{m}m {s}s")
    } else {
        format!("{s}s")
    }
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let mut out = Output::default();

    let req = slic3r_core::pipeline::Request {
        model_path: args.stl[0].clone(),
        machine_profile: args.machine.clone(),
        process_profile: args.process.clone(),
        filament_profile: args.filament[0].clone(),
        gcode_output: args.output.clone(),
        verbose: args.verbose,
    };
    let mut positions = Vec::new();
    for p in &args.object_position {
        let (x, y) = p
            .split_once(',')
            .and_then(|(x, y)| Some((x.trim().parse::<f64>().ok()?, y.trim().parse::<f64>().ok()?)))
            .ok_or_else(|| anyhow::anyhow!("--object-position expects X,Y, got {p}"))?;
        positions.push((x, y));
    }
    let mut overrides = Vec::new();
    for kv in &args.set {
        let (k, v) = kv
            .split_once('=')
            .ok_or_else(|| anyhow::anyhow!("--set expects key=value, got {kv}"))?;
        overrides.push((k.trim().to_string(), v.to_string()));
    }
    let mm = slic3r_core::pipeline::MultiMaterial {
        extra_model_paths: args.stl[1..].to_vec(),
        extra_filament_profiles: args.filament[1..].to_vec(),
        object_filaments: args.object_filament.clone(),
        object_positions: positions,
        config_overrides: overrides,
    };
    let multi_filament = args.filament.len() > 1;

    match slic3r_core::pipeline::slice_to_gcode_ex(&req, &mm) {
        Ok(r) => {
            out.success = true;
            out.print_time_seconds = r.print_time_seconds;
            out.total_time_seconds = r.total_time_seconds;
            out.print_time_hours = r.print_time_seconds / 3600.0;
            out.print_time_formatted = format_time(r.print_time_seconds);
            out.filament_used_mm = r.filament_used_mm;
            out.filament_used_g = r.filament_used_g;
            out.filament_used_cm3 = r.filament_used_cm3;
            out.layer_count = r.layer_count;
            out.bounding_box = BBox {
                x: r.bounding_box[0],
                y: r.bounding_box[1],
                z: r.bounding_box[2],
            };
            if multi_filament {
                out.filament_used_mm_per_extruder = r
                    .filament_used_mm_per_extruder
                    .iter()
                    .map(|(_, mm)| *mm)
                    .collect();
                out.tool_changes = Some(r.tool_changes);
            }
            out.gcode_path = r.gcode_path.map(|p| p.display().to_string());
            out.warnings = r.warnings;
        }
        Err(e) => {
            out.success = false;
            out.error = Some(e.to_string());
        }
    }

    std::fs::write(&args.json_output, serde_json::to_string_pretty(&out)?)?;
    if !out.success {
        eprintln!("slic3d: {}", out.error.as_deref().unwrap_or("unknown error"));
        std::process::exit(1);
    }
    Ok(())
}

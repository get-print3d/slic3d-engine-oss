//! Measure a G-code file with the ported `gcode::gcode_processor::GCodeProcessor`.
//!
//! Diagnostic helper for the accuracy work: it puts our own files and
//! OrcaSlicer's ground-truth files through one consistent instrument.
//!
//! `cargo run --release -p slic3r-core --example gcode_time -- <file.gcode>...`

use slic3r_core::gcode::gcode_processor::result::ETimeMode;
use slic3r_core::gcode::gcode_processor::GCodeProcessor;

fn main() {
    for path in std::env::args().skip(1) {
        let mut p = GCodeProcessor::new();

        if let Err(e) = p.process_file(std::path::Path::new(&path)) {
            println!("{path}: ERROR {e}");
            continue;
        }
        let res = p.result();
        let m = res.print_statistics.mode(ETimeMode::Normal);
        let n = m.layers_times.len();
        let sum: f32 = m.layers_times.iter().sum();
        println!("{path}");
        println!("  total time      {:.1} s", m.time);
        println!("  prepare time    {:.1} s", m.prepare_time);
        println!("  model time      {:.1} s", m.time - m.prepare_time);
        println!("  layers          {n}, sum(layer times) {sum:.1} s");
        let mut roles: Vec<_> = m.roles_times.clone();
        roles.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
        for (r, t) in roles {
            println!("  role {r:?} {t:.1} s");
        }
        let mut moves: Vec<_> = m.moves_times.clone();
        moves.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
        for (mv, t) in moves {
            println!("  move {mv:?} {t:.1} s");
        }
        if n > 4 {
            println!(
                "  layer times: [0]={:.2} [1]={:.2} [2]={:.2} .. [n/2]={:.2} .. [n-1]={:.2}",
                m.layers_times[0],
                m.layers_times[1],
                m.layers_times[2],
                m.layers_times[n / 2],
                m.layers_times[n - 1]
            );
        }
    }
}

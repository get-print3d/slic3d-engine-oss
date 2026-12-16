//! Port of libslic3r's G-code output layer (OrcaSlicer v2.3.2).
//!
//! Wave 3 (this module set): the G-code *reading* side, i.e. the time /
//! filament statistics engine.
//!
//! - [`gcode_reader`]    -- libslic3r/GCodeReader.{hpp,cpp}
//! - [`custom_gcode`]    -- libslic3r/CustomGCode.{hpp,cpp}
//! - [`gcode_processor`] -- libslic3r/GCode/GCodeProcessor.{hpp,cpp}
//!
//! Wave 4: the G-code *writing* side.
//!
//! - [`gcode_writer`]    -- libslic3r/GCodeWriter.{hpp,cpp}
//! - [`extruder`]        -- libslic3r/Extruder.{hpp,cpp}
//! - [`export`]          -- libslic3r/GCode.{hpp,cpp}, the driver core. The feature
//!   layers it does not cover yet are listed in its own module doc.
//! - [`cooling_buffer`]  -- libslic3r/GCode/CoolingBuffer.{hpp,cpp}
//! - [`spiral_vase`]     -- libslic3r/GCode/SpiralVase.{hpp,cpp}
//! - [`wipe`]            -- the `Wipe` class of libslic3r/GCode.{hpp,cpp}
//!
//! The expression language the custom G-code blocks are written in lives one
//! level up, in [`crate::placeholder_parser`] (libslic3r/PlaceholderParser).
//!
//! Wave 5 also brings the two modules that decide *where* a loop starts and
//! *how* the nozzle gets there:
//!
//! - [`seam_placer`]              -- libslic3r/GCode/SeamPlacer.{hpp,cpp}
//! - [`avoid_crossing_perimeters`] -- libslic3r/GCode/AvoidCrossingPerimeters.{hpp,cpp}
//!
//! Wave 5 also landed the remaining post-processing stages: [`tool_ordering`] and
//! [`tool_order_utils`], [`pressure_equalizer`], [`fan_mover`] and
//! [`post_processor`]. Of those, the pressure equalizer and the fan mover run in
//! the export chain; `tool_ordering` is ported and tested but not yet wired in,
//! because the export driver is still single-extruder; and `post_processor` never
//! spawns the configured script unless execution is explicitly opted into.
//!
//! Wave 8 adds the arc-fitting pass:
//!
//! - [`arc_fitter`] -- libslic3r/ArcFitter.{hpp,cpp} and the arc half of
//!   libslic3r/Circle.{hpp,cpp}. It is what turns a densely sampled curve into
//!   `G2`/`G3` moves; see its module doc for why it runs at emission time here.
//!
//! Wave 10 adds the variable-speed overhang pass:
//!
//! - [`extrusion_processor`] -- libslic3r/GCode/ExtrusionProcessor.hpp. It is
//!   what makes `overhang_1_4_speed` .. `overhang_4_4_speed` and
//!   `slowdown_for_curled_perimeters` mean anything; without it those five
//!   options parse and are then discarded.
//!
//! Wave 13 adds the multi-material tower: [`wipe_tower`] (GCode/WipeTower, the
//! Bambu Lab generator) and [`wipe_tower2`] (GCode/WipeTower2, every other
//! printer), planned by `Print::_make_wipe_tower` (`print/wipe_tower.rs`).
//!
//! GCode/Thumbnails and GCode/ConflictChecker are skipped: neither is on the
//! motion path.

pub mod arc_fitter;
pub mod avoid_crossing_perimeters;
pub mod cooling_buffer;
pub mod custom_gcode;
pub mod export;
pub mod extruder;
pub mod extrusion_processor;
pub mod fan_mover;
pub mod gcode_processor;
pub mod gcode_reader;
pub mod gcode_writer;
pub mod post_processor;
pub mod pressure_equalizer;
pub mod print_extents;
pub mod retract_when_crossing_perimeters;
pub mod seam_placer;
pub mod small_area_infill_flow_compensator;
pub mod spiral_vase;
pub mod tool_order_utils;
pub mod tool_ordering;
pub mod wipe;
pub mod wipe_tower;
pub mod wipe_tower2;

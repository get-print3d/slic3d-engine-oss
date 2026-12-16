//! Port of libslic3r/Extruder.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The per-filament extruder axis bookkeeping used by [`super::gcode_writer`].
//! Upstream places this in `libslic3r/Extruder.{hpp,cpp}`; `lib.rs` does not
//! pre-declare a crate-level `extruder` module, so the port lives next to its
//! only consumer, the G-code writer (AGENTS.md rule 9: work only inside the
//! files you own).
//!
//! Two deliberate deviations from the C++, both documented at their definition
//! below:
//!
//! * `Extruder` holds a *snapshot* of the `GCodeConfig` values it reads instead
//!   of a raw `GCodeConfig*`. Every one of those options is a per-extruder
//!   constant that upstream re-reads on each call; `GCodeWriter::set_extruders()`
//!   always runs after `apply_print_config()`, so the snapshot is taken at the
//!   same point upstream would first have dereferenced the pointer.
//! * `Extruder::m_share_E` / `m_share_retracted` are `static` members upstream,
//!   i.e. process-wide mutable globals shared by every `Extruder` of every
//!   `Print`. Here they become [`SharedFilamentState`], owned by the
//!   `GCodeWriter` and threaded through the mutating methods.

use crate::libslic3r::{EPSILON, MAXIMUM_EXTRUDER_NUMBER, PI};
use crate::print_config::GCodeConfig;

/// `Extruder::m_share_E` / `Extruder::m_share_retracted`.
///
/// Upstream these are `static std::vector<double>` members, so they are shared
/// by every `Extruder` in the process. They are only read when the extruder was
/// constructed with `share_extruder == true`, i.e. on a single-extruder
/// multi-material machine, where all filaments drive one physical E axis.
#[derive(Debug, Clone, PartialEq)]
pub struct SharedFilamentState {
    /// `Extruder::m_share_E`, indexed by physical extruder id.
    pub e: Vec<f64>,
    /// `Extruder::m_share_retracted`, indexed by physical extruder id.
    pub retracted: Vec<f64>,
}

impl Default for SharedFilamentState {
    fn default() -> Self {
        Self::new()
    }
}

impl SharedFilamentState {
    /// The static initialiser: `std::vector<double>(MAXIMUM_EXTRUDER_NUMBER, 0)`.
    pub fn new() -> Self {
        Self {
            e: vec![0.; MAXIMUM_EXTRUDER_NUMBER],
            retracted: vec![0.; MAXIMUM_EXTRUDER_NUMBER],
        }
    }
}

/// The `GCodeConfig` values an `Extruder` reads through `m_config`.
///
/// See the module doc for why this is a snapshot rather than a pointer. Every
/// field is named after the upstream accessor that reads it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExtruderConfig {
    /// `m_config->filament_map.get_at(m_id) - 1`, i.e. `Extruder::extruder_id()`.
    pub extruder_id: u32,
    /// `m_config->use_relative_e_distances`.
    pub use_relative_e_distances: bool,
    /// `m_config->use_firmware_retraction`.
    pub use_firmware_retraction: bool,
    /// `m_config->filament_diameter.get_at(m_id)`.
    pub filament_diameter: f64,
    /// `m_config->filament_density.get_at(m_id)`.
    pub filament_density: f64,
    /// `m_config->filament_cost.get_at(m_id)`.
    pub filament_cost: f64,
    /// `m_config->filament_flow_ratio.get_at(m_id)`.
    pub filament_flow_ratio: f64,
    /// `m_config->retract_before_wipe.get_at(m_id)` (a percentage).
    pub retract_before_wipe: f64,
    /// `m_config->retraction_length.get_at(m_id)`.
    pub retraction_length: f64,
    /// `m_config->z_hop.get_at(m_id)`.
    pub z_hop: f64,
    /// `m_config->retraction_speed.get_at(m_id)`.
    pub retraction_speed: f64,
    /// `m_config->deretraction_speed.get_at(m_id)`.
    pub deretraction_speed: f64,
    /// `m_config->retract_restart_extra.get_at(m_id)`.
    pub retract_restart_extra: f64,
    /// `m_config->retract_length_toolchange.get_at(extruder_id())`.
    pub retract_length_toolchange: f64,
    /// `m_config->retract_restart_extra_toolchange.get_at(extruder_id())`.
    pub retract_restart_extra_toolchange: f64,
    /// `m_config->travel_slope.get_at(extruder_id())`, in degrees.
    pub travel_slope_deg: f64,
}

/// `ConfigOptionVector::get_at(i)`: clamp to the last element, and yield the
/// type's default for an empty vector.
fn get_at(values: &[f64], i: usize) -> f64 {
    if values.is_empty() {
        0.
    } else {
        values[i.min(values.len() - 1)]
    }
}

fn get_at_i32(values: &[i32], i: usize) -> i32 {
    if values.is_empty() {
        0
    } else {
        values[i.min(values.len() - 1)]
    }
}

impl ExtruderConfig {
    /// Read every option `Extruder` needs for filament `id` out of `config`.
    pub fn from_config(id: u32, config: &GCodeConfig) -> Self {
        // `Extruder::extruder_id()`: `filament_map` is 1-based, and an id past
        // the end of the vector maps to physical extruder 0.
        let filament_map = config.filament_map();
        let extruder_id = if (id as usize) < filament_map.len() {
            (filament_map[id as usize] - 1).max(0) as u32
        } else {
            0
        };
        let i = id as usize;
        let e = extruder_id as usize;
        Self {
            extruder_id,
            use_relative_e_distances: config.use_relative_e_distances(),
            use_firmware_retraction: config.use_firmware_retraction(),
            filament_diameter: get_at(config.filament_diameter(), i),
            filament_density: get_at(config.filament_density(), i),
            filament_cost: get_at(config.filament_cost(), i),
            filament_flow_ratio: get_at(config.filament_flow_ratio(), i),
            retract_before_wipe: get_at(config.retract_before_wipe(), i),
            retraction_length: get_at(config.retraction_length(), i),
            z_hop: get_at(config.z_hop(), i),
            retraction_speed: get_at(config.retraction_speed(), i),
            deretraction_speed: get_at(config.deretraction_speed(), i),
            retract_restart_extra: get_at(config.retract_restart_extra(), i),
            retract_length_toolchange: get_at(config.retract_length_toolchange(), e),
            retract_restart_extra_toolchange: get_at(config.retract_restart_extra_toolchange(), e),
            travel_slope_deg: get_at(config.travel_slope(), e),
        }
    }
}

/// `class Extruder`: the state of one filament's extruder axis.
#[derive(Debug, Clone, PartialEq)]
pub struct Extruder {
    /// `Extruder::m_id`: print-wide global id of this filament.
    id: u32,
    /// `Extruder::m_E`.
    e: f64,
    /// `Extruder::m_absolute_E`.
    absolute_e: f64,
    /// `Extruder::m_retracted`.
    retracted: f64,
    /// `Extruder::m_restart_extra`.
    restart_extra: f64,
    /// `Extruder::m_e_per_mm3`.
    e_per_mm3: f64,
    /// `Extruder::m_share_extruder`.
    share_extruder: bool,
    cfg: ExtruderConfig,
}

impl Extruder {
    /// `Extruder::Extruder(id, config, share_extruder)`.
    pub fn new(id: u32, config: &GCodeConfig, share_extruder: bool) -> Self {
        Self::with_config(id, ExtruderConfig::from_config(id, config), share_extruder)
    }

    /// The same constructor against an already-resolved [`ExtruderConfig`].
    pub fn with_config(id: u32, cfg: ExtruderConfig, share_extruder: bool) -> Self {
        let mut out = Self {
            id,
            e: 0.,
            absolute_e: 0.,
            retracted: 0.,
            restart_extra: 0.,
            e_per_mm3: 0.,
            share_extruder,
            cfg,
        };
        // Upstream `reset()` also zeroes the shared vectors; the caller
        // (`GCodeWriter::set_extruders`) does that once for the whole set.
        out.e = 0.;
        out.retracted = 0.;
        out.restart_extra = 0.;
        out.absolute_e = 0.;
        // cache values that are going to be called often
        out.e_per_mm3 = out.filament_flow_ratio();
        out.e_per_mm3 /= out.filament_crossection();
        out
    }

    /// `Extruder::reset()`. `shared` is zeroed only for a share-extruder machine,
    /// matching upstream's branch on `m_share_extruder`.
    pub fn reset(&mut self, shared: &mut SharedFilamentState) {
        if self.share_extruder {
            *shared = SharedFilamentState::new();
        } else {
            self.e = 0.;
            self.retracted = 0.;
        }
        self.restart_extra = 0.;
        self.absolute_e = 0.;
    }

    /// `Extruder::id()`.
    #[inline]
    pub fn id(&self) -> u32 {
        self.id
    }

    /// `Extruder::extruder_id()`: the physical extruder this filament is mapped to.
    #[inline]
    pub fn extruder_id(&self) -> u32 {
        self.cfg.extruder_id
    }

    /// The config snapshot this extruder was built from.
    #[inline]
    pub fn config(&self) -> &ExtruderConfig {
        &self.cfg
    }

    /// `Extruder::E()`.
    #[inline]
    pub fn e(&self, shared: &SharedFilamentState) -> f64 {
        if self.share_extruder {
            shared.e[self.extruder_id() as usize]
        } else {
            self.e
        }
    }

    /// `Extruder::reset_E()`.
    ///
    /// Upstream resets *both* `m_E` and the shared slot regardless of
    /// `m_share_extruder`; reproduced verbatim.
    #[inline]
    pub fn reset_e(&mut self, shared: &mut SharedFilamentState) {
        self.e = 0.;
        shared.e[self.extruder_id() as usize] = 0.;
    }

    /// `Extruder::e_per_mm(mm3_per_mm)`.
    #[inline]
    pub fn e_per_mm(&self, mm3_per_mm: f64) -> f64 {
        mm3_per_mm * self.e_per_mm3
    }

    /// `Extruder::e_per_mm3()`.
    #[inline]
    pub fn e_per_mm3(&self) -> f64 {
        self.e_per_mm3
    }

    /// `Extruder::extrude(dE)`.
    pub fn extrude(&mut self, de: f64, shared: &mut SharedFilamentState) -> f64 {
        let eid = self.extruder_id() as usize;
        if self.share_extruder {
            if self.cfg.use_relative_e_distances {
                shared.e[eid] = 0.;
            }
            shared.e[eid] += de;
            self.absolute_e += de;
            if de < 0. {
                shared.retracted[eid] -= de;
            }
        } else {
            // in case of relative E distances we always reset to 0 before any output
            if self.cfg.use_relative_e_distances {
                self.e = 0.;
            }
            self.e += de;
            self.absolute_e += de;
            if de < 0. {
                self.retracted -= de;
            }
        }
        de
    }

    /// `Extruder::retract(length, restart_extra)`: make sure the extruder is
    /// retracted by at least `length` and return the amount actually retracted.
    pub fn retract(&mut self, length: f64, restart_extra: f64, shared: &mut SharedFilamentState) -> f64 {
        let eid = self.extruder_id() as usize;
        if self.share_extruder {
            if self.cfg.use_relative_e_distances {
                shared.e[eid] = 0.;
            }
            let to_retract = (length - shared.retracted[eid]).max(0.);
            self.restart_extra = restart_extra;
            if to_retract > 0. {
                shared.e[eid] -= to_retract;
                self.absolute_e -= to_retract;
                shared.retracted[eid] += to_retract;
            }
            to_retract
        } else {
            if self.cfg.use_relative_e_distances {
                self.e = 0.;
            }
            let to_retract = (length - self.retracted).max(0.);
            self.restart_extra = restart_extra;
            if to_retract > 0. {
                self.e -= to_retract;
                self.absolute_e -= to_retract;
                self.retracted += to_retract;
            }
            to_retract
        }
    }

    /// `Extruder::unretract()`.
    pub fn unretract(&mut self, shared: &mut SharedFilamentState) -> f64 {
        let eid = self.extruder_id() as usize;
        if self.share_extruder {
            let de = shared.retracted[eid] + self.restart_extra;
            self.extrude(de, shared);
            shared.retracted[eid] = 0.;
            self.restart_extra = 0.;
            de
        } else {
            let de = self.retracted + self.restart_extra;
            self.extrude(de, shared);
            self.retracted = 0.;
            self.restart_extra = 0.;
            de
        }
    }

    /// `Extruder::position()`: for the placeholder parser. Only meaningful with
    /// absolute extruder addressing.
    #[inline]
    pub fn position(&self) -> f64 {
        self.e
    }

    /// `Extruder::retracted()`.
    #[inline]
    pub fn retracted(&self) -> f64 {
        self.retracted
    }

    /// `Extruder::restart_extra()`.
    #[inline]
    pub fn restart_extra(&self) -> f64 {
        self.restart_extra
    }

    /// `Extruder::set_position(e)`.
    #[inline]
    pub fn set_position(&mut self, e: f64) {
        self.e = e;
    }

    /// `Extruder::set_retracted(retracted, restart_extra)`.
    pub fn set_retracted(
        &mut self,
        retracted: f64,
        restart_extra: f64,
    ) -> Result<(), crate::libslic3r::SlicingError> {
        if retracted < -EPSILON {
            return Err(crate::libslic3r::SlicingError::runtime(
                "Custom G-code reports negative z_retracted.",
            ));
        }
        if restart_extra < -EPSILON {
            return Err(crate::libslic3r::SlicingError::runtime(
                "Custom G-code reports negative z_restart_extra.",
            ));
        }
        if retracted > EPSILON {
            self.retracted = retracted;
            self.restart_extra = if restart_extra < EPSILON {
                0.
            } else {
                restart_extra
            };
        } else {
            self.retracted = 0.;
            self.restart_extra = 0.;
        }
        Ok(())
    }

    /// `Extruder::extruded_volume()`, in mm^3.
    #[inline]
    pub fn extruded_volume(&self) -> f64 {
        // Both branches of the upstream `if (m_share_extruder)` have the same body.
        self.used_filament() * self.filament_crossection()
    }

    /// `Extruder::used_filament()`, in mm.
    ///
    /// Upstream FIXME preserved: for a share-extruder machine the retracted
    /// length is *not* counted.
    #[inline]
    pub fn used_filament(&self) -> f64 {
        if self.share_extruder {
            self.absolute_e
        } else {
            self.absolute_e + self.retracted
        }
    }

    /// `Extruder::filament_diameter()`.
    #[inline]
    pub fn filament_diameter(&self) -> f64 {
        self.cfg.filament_diameter
    }

    /// `Extruder::filament_crossection()`.
    #[inline]
    pub fn filament_crossection(&self) -> f64 {
        self.filament_diameter() * self.filament_diameter() * 0.25 * PI
    }

    /// `Extruder::filament_density()`.
    #[inline]
    pub fn filament_density(&self) -> f64 {
        self.cfg.filament_density
    }

    /// `Extruder::filament_cost()`.
    #[inline]
    pub fn filament_cost(&self) -> f64 {
        self.cfg.filament_cost
    }

    /// `Extruder::filament_flow_ratio()`.
    #[inline]
    pub fn filament_flow_ratio(&self) -> f64 {
        self.cfg.filament_flow_ratio
    }

    /// `Extruder::retract_before_wipe()`: the percentage clamped into `<0, 1>`.
    #[inline]
    pub fn retract_before_wipe(&self) -> f64 {
        (self.cfg.retract_before_wipe * 0.01).clamp(0., 1.)
    }

    /// `Extruder::retraction_length()`.
    #[inline]
    pub fn retraction_length(&self) -> f64 {
        self.cfg.retraction_length
    }

    /// `Extruder::retract_lift()`.
    #[inline]
    pub fn retract_lift(&self) -> f64 {
        self.cfg.z_hop
    }

    /// `Extruder::retract_speed()`: `int(floor(v + 0.5))`.
    #[inline]
    pub fn retract_speed(&self) -> i32 {
        (self.cfg.retraction_speed + 0.5).floor() as i32
    }

    /// `Extruder::deretract_speed()`: falls back to the retraction speed when
    /// the deretraction speed is not positive.
    #[inline]
    pub fn deretract_speed(&self) -> i32 {
        let speed = (self.cfg.deretraction_speed + 0.5).floor() as i32;
        if speed > 0 {
            speed
        } else {
            self.retract_speed()
        }
    }

    /// `Extruder::retract_restart_extra()`.
    #[inline]
    pub fn retract_restart_extra(&self) -> f64 {
        self.cfg.retract_restart_extra
    }

    /// `Extruder::retract_length_toolchange()`.
    #[inline]
    pub fn retract_length_toolchange(&self) -> f64 {
        self.cfg.retract_length_toolchange
    }

    /// `Extruder::retract_restart_extra_toolchange()`.
    #[inline]
    pub fn retract_restart_extra_toolchange(&self) -> f64 {
        self.cfg.retract_restart_extra_toolchange
    }

    /// `Extruder::travel_slope()`, converted from degrees to radians.
    #[inline]
    pub fn travel_slope(&self) -> f64 {
        self.cfg.travel_slope_deg * PI / 180.
    }

    /// `Extruder::use_firmware_retraction()`.
    #[inline]
    pub fn use_firmware_retraction(&self) -> bool {
        self.cfg.use_firmware_retraction
    }
}

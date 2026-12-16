//! Port of libslic3r/Feature/FuzzySkin/FuzzySkin.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Upstream puts this in its own translation unit but it is a pure appendix of
//! `PerimeterGenerator` (it takes `PerimeterGenerator&` and writes back into it),
//! so it lives as a submodule of [`crate::perimeter_generator`], as the porting
//! guide allows for a helper that only its one caller uses.
//!
//! # Divergences, all documented at their definition
//!
//! * `std::unordered_map<FuzzySkinConfig, ExPolygons>` becomes an association
//!   `Vec` ([`FuzzifyRegions`]): `FuzzySkinConfig` carries `f64` members
//!   (`noise_scale`, `noise_persistence`) so it is not `Eq + Hash` in Rust.
//!   Upstream's iteration order over that map is unspecified; the `Vec` iterates
//!   in first-appearance order, which is deterministic. Both agree on the only
//!   thing the algorithm actually depends on: the `regions.size() == 1`
//!   fast path and the set of configs.
//! * **The random stream is deterministic**, where upstream's `random_value()`
//!   is a `thread_local` `std::mt19937` seeded from `std::random_device`. The
//!   full argument is at [`NoiseModule`]; the short form is that upstream is not
//!   reproducible, so there is no oracle to diverge *from*, and two runs of this
//!   port over one model now emit byte-identical G-code.
//! * The coherent-noise modules (`noise::module::Perlin` / `Billow` /
//!   `RidgedMulti` / `Voronoi`) come from *libnoise*, which OrcaSlicer fetches in
//!   `deps/libnoise`; they are ported in [`crate::perimeter_generator::libnoise`].

use std::cell::Cell;

use crate::algorithm::line_split::{split_line, SplitLineJunction};
use crate::arachne::extrusion_junction::{ExtrusionJunction, ExtrusionJunctions};
use crate::arachne::extrusion_line::ExtrusionLine;
use crate::clipper_utils::{offset_ex, CLIPPER_SAFETY_OFFSET};
use crate::expolygon::ExPolygons;
use crate::libslic3r::{scale_, unscale_, CoordF, CoordT};
use crate::point::{perp, Point, Points, Vec2d};
use crate::polygon::Polygon;
use crate::print_config::{FuzzySkinMode, FuzzySkinType, NoiseType, PrintRegionConfig};
use crate::surface::Surface;

// ---------------------------------------------------------------------------
// FuzzySkinConfig (PerimeterGenerator.hpp)
// ---------------------------------------------------------------------------

/// `Slic3r::FuzzySkinConfig`, declared in `PerimeterGenerator.hpp`.
///
/// Upstream also specializes `std::hash` for it; see the module doc for why the
/// port does not.
#[derive(Debug, Clone, PartialEq)]
pub struct FuzzySkinConfig {
    pub ty: FuzzySkinType,
    pub thickness: CoordT,
    pub point_distance: CoordT,
    pub fuzzy_first_layer: bool,
    pub noise_type: NoiseType,
    pub noise_scale: f64,
    pub noise_octaves: i32,
    pub noise_persistence: f64,
    pub mode: FuzzySkinMode,
}

impl FuzzySkinConfig {
    /// The aggregate initialization in `group_region_by_fuzzify`.
    pub fn from_region_config(c: &PrintRegionConfig) -> Self {
        Self {
            ty: c.fuzzy_skin(),
            thickness: scale_(c.fuzzy_skin_thickness()) as CoordT,
            point_distance: scale_(c.fuzzy_skin_point_distance()) as CoordT,
            fuzzy_first_layer: c.fuzzy_skin_first_layer(),
            noise_type: c.fuzzy_skin_noise_type(),
            noise_scale: c.fuzzy_skin_scale(),
            noise_octaves: c.fuzzy_skin_octaves(),
            noise_persistence: c.fuzzy_skin_persistence(),
            mode: c.fuzzy_skin_mode(),
        }
    }
}

/// The port of `std::unordered_map<FuzzySkinConfig, ExPolygons>`; see the module
/// doc. Empty `ExPolygons` means "the whole layer", exactly as upstream's
/// `regions_by_fuzzify[cfg] = {}` single-region optimization.
pub type FuzzifyRegions = Vec<(FuzzySkinConfig, ExPolygons)>;

/// Eigen's `Vec2d::cast<coord_t>()`: truncation toward zero, not rounding.
/// `Point::from_vec2d` rounds (it is `Point(double, double)`), so it must not be
/// used where upstream writes `.cast<coord_t>()`.
#[inline]
fn trunc_to_point(v: Vec2d) -> Point {
    Point::new(v.x as CoordT, v.y as CoordT)
}

// ---------------------------------------------------------------------------
// Noise
// ---------------------------------------------------------------------------

/// SplitMix64. Not an upstream type; see [`NoiseModule`] for why the port owns
/// its generator instead of reading a thread-local one.
#[derive(Debug, Clone)]
struct FuzzyRng {
    state: Cell<u64>,
}

impl FuzzyRng {
    #[inline]
    fn new(seed: u64) -> Self {
        Self {
            // A zero state is a SplitMix64 fixed point in the same way `0` is for
            // the thread-local form this replaced; force it off zero.
            state: Cell::new(seed | 1),
        }
    }

    /// Upstream `random_value()`: "Produces a random value between 0 and 1."
    /// Uniform on `[0, 1)`.
    ///
    /// `&self` rather than `&mut self` so that one generator can be shared by the
    /// stepping loop and the noise module without threading a `&mut` through
    /// [`NoiseModule::get_value`], whose upstream signature takes none. Not
    /// `Sync`, so the sharing stays within one call.
    #[inline]
    fn random_value(&self) -> f64 {
        let x = self.state.get().wrapping_add(0x9E37_79B9_7F4A_7C15);
        self.state.set(x);
        let mut z = x;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        // 53 significant bits, the same resolution std::uniform_real_distribution
        // gives over a 32-bit engine's doubled output.
        (z >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }
}

/// One round of SplitMix64's finalizer, used to fold seed material together.
#[inline]
fn mix64(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// The seed material shared by both fuzzing entry points: the fuzzy-skin config,
/// the slice Z, and the geometry of the run being fuzzed. See [`NoiseModule`].
///
/// Everything folded in here is a value the caller already had to compute, so the
/// seed is a pure function of the slice — no clock, no address, no thread id, no
/// iteration order.
fn fuzzy_seed(cfg: &FuzzySkinConfig, slice_z: CoordF, first: Point, last: Point, len: usize) -> u64 {
    let mut h: u64 = 0x51_7C_C1_B7_27_22_0A_95;
    let mut fold = |v: u64| h = mix64(h ^ v);
    fold(cfg.ty as i32 as u32 as u64);
    fold(cfg.thickness as u64);
    fold(cfg.point_distance as u64);
    fold(cfg.fuzzy_first_layer as u64);
    fold(cfg.noise_type as i32 as u32 as u64);
    fold(cfg.noise_scale.to_bits());
    fold(cfg.noise_octaves as u32 as u64);
    fold(cfg.noise_persistence.to_bits());
    fold(cfg.mode as i32 as u32 as u64);
    fold(slice_z.to_bits());
    fold(first.x as u64);
    fold(first.y as u64);
    fold(last.x as u64);
    fold(last.y as u64);
    fold(len as u64);
    h
}

/// `get_noise_module(const FuzzySkinConfig&)`.
///
/// Only `UniformNoise`, which `FuzzySkin.cpp` defines itself, is ported:
///
/// ```text
/// class UniformNoise: public noise::module::Module {
///     double GetValue(double, double, double) const { return random_value() * 2 - 1; }
/// };
/// ```
///
/// # Deliberate divergence: the random stream is deterministic
///
/// Upstream's `random_value()` draws from a `thread_local` `std::mt19937` seeded
/// from `std::random_device`, so **upstream's own output is not reproducible
/// between runs**. A bit-identical port is impossible by construction; the only
/// choice open to this port is *which* stream to draw from, and the two
/// candidates are "irreproducible like upstream" and "reproducible".
///
/// This port picks reproducible. The generator is owned by the `NoiseModule`,
/// seeded by [`fuzzy_seed`] from the fuzzy-skin config, the slice Z and the
/// endpoints and length of the run being fuzzed, and shared with the stepping
/// loop in [`fuzzy_polyline`] / [`fuzzy_extrusion_line`] so that the draw order
/// inside a run is exactly upstream's. Two runs of the same model therefore emit
/// byte-identical G-code, and two loops in the same slice still fuzz
/// differently because their seed material differs.
///
/// Why that is the right trade for this port:
///
/// * There is no fidelity to lose. Upstream is unreproducible, so no ground-truth
///   G-code can be matched here and no test can pin one — unlike every other
///   divergence in this crate, this one cannot move the port away from an oracle
///   it could otherwise have hit.
/// * The port has already made this call once, for the same reason: see the
///   `triangle_mesh_slicer.rs` ledger row, "Line collection is deterministic,
///   unlike upstream".
/// * The visible defect is real. The reachability harness measured 11 185 against
///   11 172 outer-wall moves on identical input (`docs/REACHABILITY.md`, *Limits*),
///   because with `rayon` the per-thread streams are consumed in whatever order
///   the scheduler picks. Downstream of that, filament and time totals differ run
///   to run for the same file.
/// * Upstream itself reaches for a position hash when it wants a reproducible
///   "random" — `pick_random_seam_point` hashes the loop's first point rather
///   than drawing from the engine. The idiom is libslic3r's own.
///
/// What is preserved: the distribution (uniform on `[0, 1)`), the number and
/// order of draws, and the one-stream-per-fuzzed-run structure.
///
/// # The coherent modules
///
/// `NoiseType::Perlin`, `Billow`, `RidgedMulti` and `Voronoi` select
/// `noise::module::{Perlin,Billow,RidgedMulti,Voronoi}` from libnoise, ported in
/// [`crate::perimeter_generator::libnoise`]. They are seeded with libnoise's
/// default seed 0 upstream too, so their `GetValue` is a pure function of the
/// point and draws nothing from the stream: only the point *spacing* (and, for
/// `Classic`, the displacement) is random. That makes their displacements
/// directly comparable with OrcaSlicer's G-code: pinned by
/// `tests::coherent_noise_matches_orcaslicers_displacements`.
#[derive(Debug, Clone)]
pub struct NoiseModule {
    kind: NoiseKind,
    rng: FuzzyRng,
}

/// The module `get_noise_module` builds.
#[derive(Debug, Clone)]
enum NoiseKind {
    /// `UniformNoise`: `random_value() * 2 - 1`.
    Uniform,
    Perlin(crate::perimeter_generator::libnoise::Perlin),
    Billow(crate::perimeter_generator::libnoise::Billow),
    RidgedMulti(Box<crate::perimeter_generator::libnoise::RidgedMulti>),
    Voronoi(crate::perimeter_generator::libnoise::Voronoi),
}

impl NoiseModule {
    /// `get_noise_module(cfg)` (FuzzySkin.cpp:41-68), plus this port's owned
    /// random stream.
    ///
    /// `SetOctaveCount` throws `ExceptionInvalidParam` outside `1..=30` upstream;
    /// the config clamps `fuzzy_skin_octaves` to `1..=10`, so an out-of-range
    /// value can only come from a hand-built config, where the module keeps its
    /// default of 6 (asserted in debug builds).
    pub fn new(cfg: &FuzzySkinConfig, seed: u64) -> Self {
        use crate::perimeter_generator::libnoise as ln;
        let kind = match cfg.noise_type {
            NoiseType::Perlin => {
                let mut m = ln::Perlin::default();
                m.frequency = 1. / cfg.noise_scale;
                let ok = m.set_octave_count(cfg.noise_octaves).is_ok();
                debug_assert!(ok, "fuzzy_skin_octaves {} out of range", cfg.noise_octaves);
                m.persistence = cfg.noise_persistence;
                NoiseKind::Perlin(m)
            }
            NoiseType::Billow => {
                let mut m = ln::Billow::default();
                m.frequency = 1. / cfg.noise_scale;
                let ok = m.set_octave_count(cfg.noise_octaves).is_ok();
                debug_assert!(ok, "fuzzy_skin_octaves {} out of range", cfg.noise_octaves);
                m.persistence = cfg.noise_persistence;
                NoiseKind::Billow(m)
            }
            NoiseType::RidgedMulti => {
                let mut m = ln::RidgedMulti::default();
                m.frequency = 1. / cfg.noise_scale;
                let ok = m.set_octave_count(cfg.noise_octaves).is_ok();
                debug_assert!(ok, "fuzzy_skin_octaves {} out of range", cfg.noise_octaves);
                NoiseKind::RidgedMulti(Box::new(m))
            }
            NoiseType::Voronoi => NoiseKind::Voronoi(ln::Voronoi {
                frequency: 1. / cfg.noise_scale,
                displacement: 1.0,
                ..Default::default()
            }),
            NoiseType::Classic => NoiseKind::Uniform,
        };
        Self {
            kind,
            rng: FuzzyRng::new(seed),
        }
    }

    /// Upstream `random_value()`, drawn from this module's own stream.
    #[inline]
    pub fn random_value(&self) -> f64 {
        self.rng.random_value()
    }

    /// `noise::module::Module::GetValue(x, y, z)`.
    #[inline]
    pub fn get_value(&self, x: f64, y: f64, z: f64) -> f64 {
        match &self.kind {
            NoiseKind::Uniform => self.random_value() * 2.0 - 1.0,
            NoiseKind::Perlin(m) => m.get_value(x, y, z),
            NoiseKind::Billow(m) => m.get_value(x, y, z),
            NoiseKind::RidgedMulti(m) => m.get_value(x, y, z),
            NoiseKind::Voronoi(m) => m.get_value(x, y, z),
        }
    }
}

// ---------------------------------------------------------------------------
// fuzzy_polyline / fuzzy_extrusion_line
// ---------------------------------------------------------------------------

/// `fuzzy_polyline(Points&, bool closed, coordf_t slice_z, const FuzzySkinConfig&)`.
///
/// Preserved quirks:
///
/// * "hardcoded: the point distance may vary between 3/4 and 5/4 the supplied
///   value" — `min_dist_between_points = point_distance * 3/4` and
///   `range_random_point_dist = point_distance / 2`.
/// * `p0` starts at `poly.back()`, i.e. the closing edge is walked first.
/// * For an open path the first point is *skipped* by flipping the `closed` flag
///   inside the loop, which also means an open path never gets its closing edge.
/// * The `while (out.size() < 3)` tail back-fills from the *end* of the source
///   and stops at index 0; if it still cannot reach three points, the polyline is
///   left untouched.
pub fn fuzzy_polyline(poly: &mut Points, mut closed: bool, slice_z: CoordF, cfg: &FuzzySkinConfig) {
    if poly.is_empty() {
        return;
    }
    let noise = NoiseModule::new(
        cfg,
        fuzzy_seed(cfg, slice_z, poly[0], *poly.last().unwrap(), poly.len()),
    );

    let min_dist_between_points = cfg.point_distance as f64 * 3. / 4.;
    let range_random_point_dist = cfg.point_distance as f64 / 2.;
    // The distance to be traversed on the line before making the first new point.
    let mut dist_left_over = noise.random_value() * (min_dist_between_points / 2.);
    let mut p0 = *poly.last().unwrap();
    let mut out: Points = Points::with_capacity(poly.len());
    for &p1 in poly.iter() {
        if !closed {
            // Skip the first point for open path.
            closed = true;
            p0 = p1;
            continue;
        }
        // `a` is the (next) new point between p0 and p1.
        let p0p1: Vec2d = (p1 - p0).to_vec2d();
        let p0p1_size = p0p1.norm();
        let mut p0pa_dist = dist_left_over;
        while p0pa_dist < p0p1_size {
            let pa = p0 + trunc_to_point(p0p1 * (p0pa_dist / p0p1_size));
            let r =
                noise.get_value(unscale_(pa.x as f64), unscale_(pa.y as f64), slice_z) * cfg.thickness as f64;
            out.push(pa + trunc_to_point(perp(p0p1).normalized() * r));
            p0pa_dist += min_dist_between_points + noise.random_value() * range_random_point_dist;
        }
        dist_left_over = p0pa_dist - p0p1_size;
        p0 = p1;
    }
    while out.len() < 3 {
        let mut point_idx = poly.len() - 2;
        out.push(poly[point_idx]);
        if point_idx == 0 {
            break;
        }
        point_idx -= 1;
        let _ = point_idx; // upstream decrements a variable it then re-initializes.
    }
    if out.len() >= 3 {
        *poly = out;
    }
}

/// `fuzzy_extrusion_line(Arachne::ExtrusionJunctions&, coordf_t slice_z, const FuzzySkinConfig&)`.
///
/// Preserved quirks:
///
/// * The `min_extrusion_width = 0.01` workaround constant, kept verbatim
///   including its comment: "The width must more than
///   `layer_height * (1 - 0.25 * PI) * 1.05`".
/// * `if (p0->p == p1.p)` copies the junction through unchanged, which is how
///   the closing junction of a closed line survives.
/// * The three `FuzzySkinMode` branches differ in *which* of position and width
///   they perturb; `Combined` moves by half the width change.
/// * The endpoint fix-up at the end copies `out.back()` into `out.front()` (not
///   the other way round) when the source was closed.
pub fn fuzzy_extrusion_line(ext_lines: &mut ExtrusionJunctions, slice_z: CoordF, cfg: &FuzzySkinConfig) {
    if ext_lines.is_empty() {
        return;
    }
    let noise = NoiseModule::new(
        cfg,
        fuzzy_seed(
            cfg,
            slice_z,
            ext_lines[0].p,
            ext_lines.last().unwrap().p,
            ext_lines.len(),
        ),
    );

    let min_dist_between_points = cfg.point_distance as f64 * 3. / 4.;
    let range_random_point_dist = cfg.point_distance as f64 / 2.;
    // Workaround for many print options. Need overwrite formula with the layer
    // height parameter. The width must more than
    // >>> layer_height * (1 - 0.25 * PI) * 1.05 <<< (last num is the coeff of
    // overlay error case).
    let min_extrusion_width: f64 = 0.01;
    let mut dist_left_over = noise.random_value() * (min_dist_between_points / 2.);

    let mut p0 = ext_lines[0];
    let mut out: ExtrusionJunctions = ExtrusionJunctions::with_capacity(ext_lines.len());
    for &p1 in ext_lines.iter() {
        if p0.p == p1.p {
            // Connect endpoints.
            out.push(ExtrusionJunction::new(p1.p, p1.w, p1.perimeter_index));
            continue;
        }

        let p0p1: Vec2d = (p1.p - p0.p).to_vec2d();
        let p0p1_size = p0p1.norm();
        let mut p0pa_dist = dist_left_over;
        while p0pa_dist < p0p1_size {
            let pa = p0.p + trunc_to_point(p0p1 * (p0pa_dist / p0p1_size));
            let r =
                noise.get_value(unscale_(pa.x as f64), unscale_(pa.y as f64), slice_z) * cfg.thickness as f64;
            match cfg.mode {
                FuzzySkinMode::Displacement => {
                    out.push(ExtrusionJunction::new(
                        pa + trunc_to_point(perp(p0p1).normalized() * r),
                        p1.w,
                        p1.perimeter_index,
                    ));
                }
                FuzzySkinMode::Extrusion => {
                    let w = (p1.w as f64 + r + min_extrusion_width).max(min_extrusion_width);
                    out.push(ExtrusionJunction::new(pa, w as CoordT, p1.perimeter_index));
                }
                FuzzySkinMode::Combined => {
                    // 0.05 - minimum width of extruded line.
                    let rad = (p1.w as f64 + r + min_extrusion_width).max(min_extrusion_width);
                    out.push(ExtrusionJunction::new(
                        pa + trunc_to_point(perp(p0p1).normalized() * ((rad - p1.w as f64) / 2.)),
                        rad as CoordT,
                        p1.perimeter_index,
                    ));
                }
            }
            p0pa_dist += min_dist_between_points + noise.random_value() * range_random_point_dist;
        }
        dist_left_over = p0pa_dist - p0p1_size;
        p0 = p1;
    }

    while out.len() < 3 {
        let point_idx = ext_lines.len() - 2;
        out.push(ExtrusionJunction::new(
            ext_lines[point_idx].p,
            ext_lines[point_idx].w,
            ext_lines[point_idx].perimeter_index,
        ));
        if point_idx == 0 {
            break;
        }
    }

    if ext_lines.last().unwrap().p == ext_lines[0].p {
        // Connect endpoints.
        let back = *out.last().unwrap();
        out[0].p = back.p;
        out[0].w = back.w;
    }

    if out.len() >= 3 {
        *ext_lines = out;
    }
}

// ---------------------------------------------------------------------------
// group_region_by_fuzzify / should_fuzzify / apply_fuzzy_skin
// ---------------------------------------------------------------------------

/// The result of `group_region_by_fuzzify(PerimeterGenerator&)`: upstream writes
/// its three outputs straight into the generator, this returns them.
#[derive(Debug, Clone, Default)]
pub struct FuzzifyGrouping {
    pub regions_by_fuzzify: FuzzifyRegions,
    pub has_fuzzy_skin: bool,
    pub has_fuzzy_hole: bool,
}

/// `group_region_by_fuzzify(PerimeterGenerator& g)`.
///
/// `compatible_regions` is upstream's `*g.compatible_regions`, reduced to the two
/// things it reads off every `LayerRegion`: its `PrintRegionConfig` and its
/// slice surfaces.
pub fn group_region_by_fuzzify(compatible_regions: &[(&PrintRegionConfig, &[Surface])]) -> FuzzifyGrouping {
    let mut out = FuzzifyGrouping::default();

    // std::unordered_map<FuzzySkinConfig, SurfacesPtr> regions;
    let mut regions: Vec<(FuzzySkinConfig, Vec<Surface>)> = Vec::new();
    for (region_config, surfaces) in compatible_regions {
        let cfg = FuzzySkinConfig::from_region_config(region_config);
        let slot = match regions.iter().position(|(c, _)| *c == cfg) {
            Some(i) => i,
            None => {
                regions.push((cfg.clone(), Vec::new()));
                regions.len() - 1
            }
        };
        for surface in surfaces.iter() {
            regions[slot].1.push(surface.clone());
        }

        if cfg.ty != FuzzySkinType::None {
            out.has_fuzzy_skin = true;
            if cfg.ty != FuzzySkinType::External {
                out.has_fuzzy_hole = true;
            }
        }
    }

    if regions.len() == 1 {
        // optimization
        out.regions_by_fuzzify
            .push((regions.into_iter().next().unwrap().0, ExPolygons::new()));
        return out;
    }

    for (cfg, surfaces) in regions {
        let expolys: ExPolygons = surfaces.iter().map(|s| s.expolygon.clone()).collect();
        out.regions_by_fuzzify
            .push((cfg, offset_ex(&expolys, CLIPPER_SAFETY_OFFSET)));
    }
    out
}

/// `should_fuzzify(const FuzzySkinConfig&, int layer_id, size_t loop_idx, bool is_contour)`.
///
/// Preserved quirk: `fuzzify_holes` is `fuzzify_contours && (All || AllWalls)`,
/// so a hole is never fuzzified on an inset that a contour would not be.
pub fn should_fuzzify(config: &FuzzySkinConfig, layer_id: i32, loop_idx: usize, is_contour: bool) -> bool {
    let fuzziy_type = config.ty;

    // `b37f68d77` added the second arm. `None` is now "painted only" and
    // `DisabledFuzzy` is off; both skip the unpainted path here, so the only
    // place the two differ is `Print::apply`'s promotion of a painted region
    // (see `print::apply`). Without this arm, `fuzzy_skin`'s v2.3.2 default of
    // `disabled_fuzzy` would fuzzify everything.
    if fuzziy_type == FuzzySkinType::None || fuzziy_type == FuzzySkinType::DisabledFuzzy {
        return false;
    }
    if !config.fuzzy_first_layer && layer_id <= 0 {
        // Do not fuzzy first layer unless told to.
        return false;
    }

    let fuzzify_contours = loop_idx == 0 || fuzziy_type == FuzzySkinType::AllWalls;
    let fuzzify_holes =
        fuzzify_contours && (fuzziy_type == FuzzySkinType::All || fuzziy_type == FuzzySkinType::AllWalls);

    if is_contour {
        fuzzify_contours
    } else {
        fuzzify_holes
    }
}

/// `apply_fuzzy_skin(const Polygon&, const PerimeterGenerator&, size_t loop_idx, bool is_contour)`.
pub fn apply_fuzzy_skin_polygon(
    polygon: &Polygon,
    regions: &FuzzifyRegions,
    slice_z: CoordF,
    layer_id: i32,
    loop_idx: usize,
    is_contour: bool,
) -> Polygon {
    if regions.len() == 1 {
        // optimization
        let config = &regions[0].0;
        if !should_fuzzify(config, layer_id, loop_idx, is_contour) {
            return polygon.clone();
        }
        let mut fuzzified = polygon.clone();
        fuzzy_polyline(&mut fuzzified.points, true, slice_z, config);
        return fuzzified;
    }

    // Find all affective regions.
    let fuzzified_regions: Vec<&(FuzzySkinConfig, ExPolygons)> = regions
        .iter()
        .filter(|(cfg, _)| should_fuzzify(cfg, layer_id, loop_idx, is_contour))
        .collect();
    if fuzzified_regions.is_empty() {
        return polygon.clone();
    }
    // not ported: the DEBUG_FUZZY SVG dump.

    // Split the loops into lines with different config, and fuzzy them separately.
    let mut fuzzified = polygon.clone();
    for (cfg, clip) in fuzzified_regions {
        let splitted = split_line(&fuzzified.points, clip, true);
        if splitted.is_empty() {
            // No intersection, skip.
            continue;
        }

        if splitted.iter().all(|j: &SplitLineJunction| j.clipped) {
            // The entire polygon is fuzzified.
            fuzzy_polyline(&mut fuzzified.points, true, slice_z, cfg);
        } else {
            let mut segment: Points = Points::with_capacity(splitted.len());
            fuzzified.points.clear();

            for p in &splitted {
                if p.clipped {
                    segment.push(p.p);
                } else if segment.is_empty() {
                    fuzzified.points.push(p.p);
                } else {
                    segment.push(p.p);
                    fuzzy_current_segment(&mut segment, &mut fuzzified.points, slice_z, cfg);
                }
            }
            if !segment.is_empty() {
                // Close the loop.
                segment.push(splitted[0].p);
                fuzzy_current_segment(&mut segment, &mut fuzzified.points, slice_z, cfg);
            }
        }
    }

    fuzzified
}

/// The `fuzzy_current_segment` lambda of `apply_fuzzy_skin(const Polygon&, ...)`.
///
/// Preserved quirk: the first point of the segment is pushed *before* fuzzing and
/// the last point *after*, so both ends of every clipped run stay exactly where
/// the split put them, and the run's own first point appears twice.
fn fuzzy_current_segment(segment: &mut Points, out: &mut Points, slice_z: CoordF, cfg: &FuzzySkinConfig) {
    out.push(segment[0]);
    let back = *segment.last().unwrap();
    fuzzy_polyline(segment, false, slice_z, cfg);
    out.extend_from_slice(segment);
    out.push(back);
    segment.clear();
}

/// `apply_fuzzy_skin(Arachne::ExtrusionLine*, const PerimeterGenerator&, bool is_contour)`.
pub fn apply_fuzzy_skin_extrusion(
    extrusion: &mut ExtrusionLine,
    regions: &FuzzifyRegions,
    slice_z: CoordF,
    layer_id: i32,
    is_contour: bool,
) {
    if regions.len() == 1 {
        // optimization
        let config = &regions[0].0;
        if should_fuzzify(config, layer_id, extrusion.inset_idx, is_contour) {
            fuzzy_extrusion_line(&mut extrusion.junctions, slice_z, config);
        }
        return;
    }

    let fuzzified_regions: Vec<&(FuzzySkinConfig, ExPolygons)> = regions
        .iter()
        .filter(|(cfg, _)| should_fuzzify(cfg, layer_id, extrusion.inset_idx, is_contour))
        .collect();
    if fuzzified_regions.is_empty() {
        return;
    }

    for (cfg, clip) in fuzzified_regions {
        let points = crate::arachne::extrusion_line::to_points(extrusion);
        let splitted = split_line(&points, clip, false);
        if splitted.is_empty() {
            continue;
        }

        if splitted.iter().all(|j: &SplitLineJunction| j.clipped) {
            fuzzy_extrusion_line(&mut extrusion.junctions, slice_z, cfg);
        } else {
            let current_ext = extrusion.junctions.clone();
            let mut segment: ExtrusionJunctions = ExtrusionJunctions::with_capacity(current_ext.len());
            extrusion.junctions.clear();

            let to_ex_junction = |j: &SplitLineJunction| -> ExtrusionJunction {
                let mut res = current_ext[j.get_src_index()];
                if !j.is_src() {
                    res.p = j.p;
                }
                res
            };

            for p in &splitted {
                if p.clipped {
                    segment.push(to_ex_junction(p));
                } else if segment.is_empty() {
                    extrusion.junctions.push(to_ex_junction(p));
                } else {
                    segment.push(to_ex_junction(p));
                    fuzzy_current_segment_ext(&mut segment, &mut extrusion.junctions, slice_z, cfg);
                }
            }
            if !segment.is_empty() {
                fuzzy_current_segment_ext(&mut segment, &mut extrusion.junctions, slice_z, cfg);
            }
        }
    }
}

/// The `fuzzy_current_segment` lambda of `apply_fuzzy_skin(Arachne::ExtrusionLine*, ...)`.
///
/// Note the asymmetry with the `Polygon` overload: this one does **not** append
/// `splitted.front()` to close the loop before the trailing flush.
fn fuzzy_current_segment_ext(
    segment: &mut ExtrusionJunctions,
    out: &mut ExtrusionJunctions,
    slice_z: CoordF,
    cfg: &FuzzySkinConfig,
) {
    out.push(segment[0]);
    let back = *segment.last().unwrap();
    fuzzy_extrusion_line(segment, slice_z, cfg);
    out.extend_from_slice(segment);
    out.push(back);
    segment.clear();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The displacement each coherent noise type gives a fuzzed outer-wall
    /// point, against OrcaSlicer 2.3.2's own G-code for the same cube (see
    /// `tests/fixtures/fuzzy_skin/README.md` for how the points were read).
    ///
    /// The G-code prints 3 decimals, so a faithful module lands within about a
    /// micrometre; a handful of points per file sit where the seam split and
    /// clip interpolate a new point on a fuzzed segment, so the bar is 97% of
    /// the points within 2 µm, not all of them. A wrong hash, vector table,
    /// curve or octave loop puts almost every point hundreds of micrometres off.
    #[test]
    fn coherent_noise_matches_orcaslicers_displacements() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/fuzzy_skin");
        for (name, noise_type) in [
            ("perlin", NoiseType::Perlin),
            ("billow", NoiseType::Billow),
            ("ridgedmulti", NoiseType::RidgedMulti),
            ("voronoi", NoiseType::Voronoi),
        ] {
            let cfg = FuzzySkinConfig {
                ty: FuzzySkinType::External,
                thickness: scale_(0.3) as CoordT,
                point_distance: scale_(0.8) as CoordT,
                fuzzy_first_layer: false,
                noise_type,
                noise_scale: 1.0,
                noise_octaves: 4,
                noise_persistence: 0.5,
                mode: FuzzySkinMode::Displacement,
            };
            let noise = NoiseModule::new(&cfg, 1);
            let text = std::fs::read_to_string(dir.join(format!("M1_P1_fuzzy_external_{name}.csv")))
                .expect("fuzzy skin fixture");
            let mut n = 0usize;
            let mut close = 0usize;
            for line in text.lines().filter(|l| !l.starts_with('#') && !l.is_empty()) {
                let v: Vec<f64> = line.split(',').map(|s| s.parse().expect("number")).collect();
                let ours = noise.get_value(v[0], v[1], v[2]) * 0.3;
                n += 1;
                if (ours - v[3]).abs() <= 0.002 {
                    close += 1;
                }
            }
            assert_eq!(n, 400, "{name}: fixture size");
            assert!(
                close as f64 >= 0.97 * n as f64,
                "{name}: {close} of {n} displacements within 2 um of OrcaSlicer's"
            );
        }
    }

    /// The coherent modules are pure functions of the point: evaluating one must
    /// not advance the random stream the point spacing draws from.
    #[test]
    fn coherent_noise_draws_nothing_from_the_stream() {
        let mut cfg = FuzzySkinConfig {
            ty: FuzzySkinType::External,
            thickness: scale_(0.3) as CoordT,
            point_distance: scale_(0.8) as CoordT,
            fuzzy_first_layer: false,
            noise_type: NoiseType::Perlin,
            noise_scale: 1.0,
            noise_octaves: 4,
            noise_persistence: 0.5,
            mode: FuzzySkinMode::Displacement,
        };
        let a = NoiseModule::new(&cfg, 7);
        let b = NoiseModule::new(&cfg, 7);
        let _ = a.get_value(1.25, -3.5, 0.3);
        assert_eq!(a.random_value(), b.random_value());
        cfg.noise_type = NoiseType::Classic;
        let c = NoiseModule::new(&cfg, 7);
        let d = NoiseModule::new(&cfg, 7);
        let _ = c.get_value(1.25, -3.5, 0.3);
        assert_ne!(c.random_value(), d.random_value());
    }
}

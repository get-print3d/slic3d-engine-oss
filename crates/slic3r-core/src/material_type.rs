//! Port of libslic3r/MaterialType.{hpp,cpp} (OrcaSlicer v2.3.2): the static
//! table of per-filament-type physical constants.
//!
//! Only the brim generator reads this table today — [`get_adhesion_coefficient`]
//! and [`get_thermal_length`] feed the `btAutoBrim` estimator in
//! [`crate::brim`]. The temperature and yield-strength accessors are ported
//! alongside them because they read the same rows.
//!
//! **`filament_adhesiveness_category` is not an input here.** The name invites
//! the assumption that the config option feeds the brim's adhesion coefficient;
//! it does not. Upstream reads that option in exactly two places, both of them
//! the wipe tower (`WipeTower.cpp`, and `Print::_make_wipe_tower` handing it to
//! `WipeTower::set_filament_categories`), where it groups filaments into tower
//! blocks by whether they stick to each other. The brim's coefficient comes from
//! this table keyed on `filament_type`. Pinned by
//! `brim::tests::the_filaments_adhesion_reaches_the_auto_brim_decision`.
//!
//! The lookup is by exact filament type name (`filament_type` in the config),
//! and every accessor writes its default first and then overwrites it only on a
//! hit, so an unknown filament silently gets the default — the `bool` return
//! says whether the name was known.

/// `DEFAULT_MIN_TEMP`.
pub const DEFAULT_MIN_TEMP: i32 = 190;
/// `DEFAULT_MAX_TEMP`.
pub const DEFAULT_MAX_TEMP: i32 = 300;
/// `DEFAULT_CHAMBER_MIN_TEMP`.
pub const DEFAULT_CHAMBER_MIN_TEMP: i32 = 0;
/// `DEFAULT_CHAMBER_MAX_TEMP`.
pub const DEFAULT_CHAMBER_MAX_TEMP: i32 = 100;
/// `DEFAULT_ADHESION_COEFFICIENT`.
pub const DEFAULT_ADHESION_COEFFICIENT: f64 = 1.0;
/// `DEFAULT_YIELD_STRENGTH`.
pub const DEFAULT_YIELD_STRENGTH: f64 = 0.02;
/// `DEFAULT_THERMAL_LENGTH`.
pub const DEFAULT_THERMAL_LENGTH: f64 = 200.0;

/// `struct MaterialTypeInfo`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MaterialTypeInfo {
    pub name: &'static str,
    pub min_temp: i32,
    pub max_temp: i32,
    pub chamber_min_temp: i32,
    pub chamber_max_temp: i32,
    pub adhesion_coefficient: f64,
    pub yield_strength: f64,
    pub thermal_length: f64,
}

#[allow(clippy::too_many_arguments)]
const fn m(
    name: &'static str,
    min_temp: i32,
    max_temp: i32,
    chamber_min_temp: i32,
    chamber_max_temp: i32,
    adhesion_coefficient: f64,
    yield_strength: f64,
    thermal_length: f64,
) -> MaterialTypeInfo {
    MaterialTypeInfo {
        name,
        min_temp,
        max_temp,
        chamber_min_temp,
        chamber_max_temp,
        adhesion_coefficient,
        yield_strength,
        thermal_length,
    }
}

/// `MaterialType::all()`.
///
/// The order is upstream's; [`find`] returns the *first* match, so a duplicate
/// name would resolve to the earlier row (there are none in this revision).
pub const MATERIAL_TYPES: &[MaterialTypeInfo] = &[
    m("ABS", 190, 300, 50, 65, 1., 0.1, 100.),
    m("ABS-CF", 220, 300, 50, 65, 1., 0.1, 100.),
    m("ABS-GF", 240, 280, 50, 65, 1., 0.1, 100.),
    m("ASA", 220, 300, 50, 65, 1., 0.1, 100.),
    m("ASA-CF", 230, 300, 50, 65, 1., 0.1, 100.),
    m("ASA-GF", 240, 300, 50, 65, 1., 0.1, 100.),
    m("ASA-AERO", 240, 280, 50, 65, 1., 0.1, 100.),
    m("BVOH", 190, 240, 0, 70, 1., 0.02, 200.),
    m("EVA", 175, 220, 0, 50, 1., 0.02, 200.),
    m("FLEX", 210, 230, 0, 50, 0.5, 0.02, 1000.),
    m("HIPS", 220, 270, 50, 60, 1., 0.02, 200.),
    m("PA", 235, 280, 50, 60, 1., 0.02, 100.),
    m("PA-CF", 240, 315, 50, 60, 1., 0.02, 100.),
    m("PA-GF", 240, 290, 50, 60, 1., 0.02, 100.),
    m("PA6", 260, 300, 50, 60, 1., 0.02, 100.),
    m("PA6-CF", 230, 300, 50, 60, 1., 0.02, 100.),
    m("PA6-GF", 260, 300, 50, 60, 1., 0.02, 100.),
    m("PA11", 275, 295, 50, 60, 1., 0.02, 100.),
    m("PA11-CF", 275, 295, 50, 60, 1., 0.02, 100.),
    m("PA11-GF", 275, 295, 50, 60, 1., 0.02, 100.),
    m("PA12", 250, 270, 50, 60, 1., 0.02, 100.),
    m("PA12-CF", 250, 300, 50, 60, 1., 0.02, 100.),
    m("PA12-GF", 255, 270, 50, 60, 1., 0.02, 100.),
    m("PAHT", 260, 310, 55, 65, 1., 0.02, 200.),
    m("PAHT-CF", 270, 310, 55, 65, 1., 0.02, 200.),
    m("PAHT-GF", 270, 310, 55, 65, 1., 0.02, 200.),
    m("PC", 240, 300, 60, 70, 1., 0.02, 40.),
    m("PC-ABS", 230, 270, 60, 70, 1., 0.02, 80.),
    m("PC-CF", 270, 295, 60, 70, 1., 0.02, 80.),
    m("PC-PBT", 260, 300, 60, 70, 1., 0.02, 40.),
    m("PCL", 130, 170, 0, 45, 1., 0.02, 200.),
    m("PCTG", 220, 300, 0, 55, 2., 0.02, 200.),
    m("PE", 175, 260, 45, 60, 1., 0.02, 200.),
    m("PE-CF", 175, 260, 45, 60, 1., 0.02, 200.),
    m("PE-GF", 230, 270, 45, 60, 1., 0.02, 200.),
    m("PEI-1010", 370, 430, 80, 100, 1., 0.02, 200.),
    m("PEI-1010-CF", 380, 430, 80, 100, 1., 0.02, 200.),
    m("PEI-1010-GF", 380, 430, 80, 100, 1., 0.02, 200.),
    m("PEI-9085", 350, 390, 80, 100, 1., 0.02, 200.),
    m("PEI-9085-CF", 365, 390, 80, 100, 1., 0.02, 200.),
    m("PEI-9085-GF", 370, 390, 80, 100, 1., 0.02, 200.),
    m("PEEK", 350, 460, 80, 100, 1., 0.02, 200.),
    m("PEEK-CF", 380, 410, 80, 100, 1., 0.02, 200.),
    m("PEEK-GF", 375, 410, 80, 100, 1., 0.02, 200.),
    m("PEKK", 325, 400, 80, 100, 1., 0.02, 200.),
    m("PEKK-CF", 360, 400, 80, 100, 1., 0.02, 200.),
    m("PES", 340, 390, 80, 100, 1., 0.02, 200.),
    m("PET", 200, 290, 0, 55, 2., 0.3, 100.),
    m("PET-CF", 240, 320, 0, 55, 2., 0.3, 100.),
    m("PET-GF", 280, 320, 0, 55, 2., 0.3, 100.),
    m("PETG", 190, 260, 0, 55, 2., 0.3, 100.),
    m("PETG-CF", 230, 290, 0, 55, 1., 0.3, 100.),
    m("PETG-GF", 210, 270, 0, 55, 1., 0.3, 100.),
    m("PHA", 190, 250, 0, 55, 1., 0.02, 200.),
    m("PI", 390, 410, 90, 100, 1., 0.02, 200.),
    m("PLA", 180, 240, 0, 45, 1., 0.02, 200.),
    m("PLA-AERO", 220, 270, 0, 55, 1., 0.02, 200.),
    m("PLA-CF", 190, 250, 0, 50, 1., 0.02, 200.),
    m("POM", 210, 250, 50, 65, 1., 0.02, 200.),
    m("PP", 200, 240, 45, 60, 1., 0.02, 200.),
    m("PP-CF", 210, 250, 45, 60, 1., 0.02, 200.),
    m("PP-GF", 220, 260, 45, 60, 1., 0.02, 200.),
    m("PPA-CF", 260, 300, 55, 70, 1., 0.02, 200.),
    m("PPA-GF", 260, 290, 55, 70, 1., 0.02, 200.),
    m("PPS", 300, 345, 90, 100, 1., 0.02, 200.),
    m("PPS-CF", 295, 350, 90, 100, 1., 0.02, 200.),
    m("PPSU", 360, 420, 90, 100, 1., 0.02, 200.),
    m("PSU", 350, 380, 90, 100, 1., 0.02, 200.),
    m("PVA", 185, 250, 0, 60, 1., 0.02, 200.),
    m("PVB", 190, 250, 0, 55, 1., 0.02, 200.),
    m("PVDF", 245, 265, 40, 60, 1., 0.02, 200.),
    m("SBS", 195, 250, 0, 55, 1., 0.02, 200.),
    m("TPI", 420, 445, 90, 100, 1., 0.02, 200.),
    m("TPU", 175, 260, 0, 50, 0.5, 0.02, 1000.),
];

/// `MaterialType::all()`.
#[inline]
pub fn all() -> &'static [MaterialTypeInfo] {
    MATERIAL_TYPES
}

/// `MaterialType::find(name)`: an exact, case-sensitive name match.
pub fn find(name: &str) -> Option<&'static MaterialTypeInfo> {
    MATERIAL_TYPES.iter().find(|info| info.name == name)
}

/// `MaterialType::get_temperature_range(type, min_temp, max_temp)`.
pub fn get_temperature_range(ty: &str) -> (i32, i32, bool) {
    match find(ty) {
        Some(info) => (info.min_temp, info.max_temp, true),
        None => (DEFAULT_MIN_TEMP, DEFAULT_MAX_TEMP, false),
    }
}

/// `MaterialType::get_chamber_temperature_range(type, chamber_min_temp, chamber_max_temp)`.
pub fn get_chamber_temperature_range(ty: &str) -> (i32, i32, bool) {
    match find(ty) {
        Some(info) => (info.chamber_min_temp, info.chamber_max_temp, true),
        None => (DEFAULT_CHAMBER_MIN_TEMP, DEFAULT_CHAMBER_MAX_TEMP, false),
    }
}

/// `MaterialType::get_adhesion_coefficient(type, adhesion_coefficient)`.
///
/// The `bool` is upstream's return value: `true` when the name was found. The
/// `Brim.cpp` callers ignore it and keep whatever was written, which on a miss is
/// [`DEFAULT_ADHESION_COEFFICIENT`].
pub fn get_adhesion_coefficient(ty: &str) -> (f64, bool) {
    match find(ty) {
        Some(info) => (info.adhesion_coefficient, true),
        None => (DEFAULT_ADHESION_COEFFICIENT, false),
    }
}

/// `MaterialType::get_yield_strength(type, yield_strength)`.
pub fn get_yield_strength(ty: &str) -> (f64, bool) {
    match find(ty) {
        Some(info) => (info.yield_strength, true),
        None => (DEFAULT_YIELD_STRENGTH, false),
    }
}

/// `MaterialType::get_thermal_length(type, thermal_length)`.
pub fn get_thermal_length(ty: &str) -> (f64, bool) {
    match find(ty) {
        Some(info) => (info.thermal_length, true),
        None => (DEFAULT_THERMAL_LENGTH, false),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_has_every_upstream_row() {
        assert_eq!(MATERIAL_TYPES.len(), 74);
    }

    #[test]
    fn adhesion_and_thermal_length_match_the_table() {
        // The rows the brim estimator actually distinguishes.
        assert_eq!(get_adhesion_coefficient("PLA"), (1.0, true));
        assert_eq!(get_thermal_length("PLA"), (200.0, true));
        assert_eq!(get_adhesion_coefficient("PETG"), (2.0, true));
        assert_eq!(get_thermal_length("PETG"), (100.0, true));
        assert_eq!(get_adhesion_coefficient("TPU"), (0.5, true));
        assert_eq!(get_thermal_length("TPU"), (1000.0, true));
        assert_eq!(get_thermal_length("PC"), (40.0, true));
    }

    #[test]
    fn an_unknown_filament_type_gets_the_defaults() {
        // `filament_type` carries the bare type ("PLA"), not the preset name, so
        // a preset name is a miss and lands on the defaults.
        assert_eq!(
            get_adhesion_coefficient("Generic PLA"),
            (DEFAULT_ADHESION_COEFFICIENT, false)
        );
        assert_eq!(
            get_thermal_length("not a filament"),
            (DEFAULT_THERMAL_LENGTH, false)
        );
        assert!(find("pla").is_none(), "the lookup is case sensitive");
    }

    #[test]
    fn every_name_is_unique() {
        let mut names: Vec<&str> = MATERIAL_TYPES.iter().map(|i| i.name).collect();
        names.sort_unstable();
        let before = names.len();
        names.dedup();
        assert_eq!(names.len(), before);
    }
}

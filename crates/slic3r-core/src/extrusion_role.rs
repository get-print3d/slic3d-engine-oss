//! Port of the `ExtrusionRole` / `ExtrusionLoopRole` part of
//! libslic3r/ExtrusionEntity.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Upstream keeps the role enum and the `role_to_string` / `string_to_role`
//! converters inside `ExtrusionEntity`; they are split out here because the
//! G-code processor only needs the role (the `;TYPE:` / `; FEATURE: ` comment
//! tags are the exact strings returned by [`role_to_string`]).

/// Each ExtrusionRole value identifies a distinct set of { extruder, speed }.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
#[repr(u8)]
pub enum ExtrusionRole {
    #[default]
    None = 0,
    Perimeter,
    ExternalPerimeter,
    OverhangPerimeter,
    InternalInfill,
    SolidInfill,
    TopSolidInfill,
    BottomSurface,
    Ironing,
    BridgeInfill,
    InternalBridgeInfill,
    GapFill,
    Skirt,
    Brim,
    SupportMaterial,
    SupportMaterialInterface,
    SupportTransition,
    WipeTower,
    Custom,
    /// Extrusion role for a collection with multiple extrusion roles.
    Mixed,
    Count,
}

/// Number of roles (`erCount`).
pub const EXTRUSION_ROLE_COUNT: usize = ExtrusionRole::Count as usize;

impl ExtrusionRole {
    /// All roles in declaration order (excluding `Count`).
    pub const ALL: [ExtrusionRole; EXTRUSION_ROLE_COUNT] = [
        ExtrusionRole::None,
        ExtrusionRole::Perimeter,
        ExtrusionRole::ExternalPerimeter,
        ExtrusionRole::OverhangPerimeter,
        ExtrusionRole::InternalInfill,
        ExtrusionRole::SolidInfill,
        ExtrusionRole::TopSolidInfill,
        ExtrusionRole::BottomSurface,
        ExtrusionRole::Ironing,
        ExtrusionRole::BridgeInfill,
        ExtrusionRole::InternalBridgeInfill,
        ExtrusionRole::GapFill,
        ExtrusionRole::Skirt,
        ExtrusionRole::Brim,
        ExtrusionRole::SupportMaterial,
        ExtrusionRole::SupportMaterialInterface,
        ExtrusionRole::SupportTransition,
        ExtrusionRole::WipeTower,
        ExtrusionRole::Custom,
        ExtrusionRole::Mixed,
    ];

    /// `static_cast<ExtrusionRole>(i)`; out of range maps to `Count`.
    #[inline]
    pub fn from_index(i: usize) -> ExtrusionRole {
        if i < EXTRUSION_ROLE_COUNT {
            Self::ALL[i]
        } else {
            ExtrusionRole::Count
        }
    }

    #[inline]
    pub fn index(self) -> usize {
        self as usize
    }
}

/// Special flags describing loop (`ExtrusionLoopRole`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum ExtrusionLoopRole {
    #[default]
    Default = 0x0,
    /// Loop for the hole, not for the contour
    Hole = 0x1,
    /// Loop that is the most closest to infill
    Internal = 0x2,
    Skirt = 0x4,
}

#[inline]
pub fn is_perimeter(role: ExtrusionRole) -> bool {
    matches!(
        role,
        ExtrusionRole::Perimeter | ExtrusionRole::ExternalPerimeter | ExtrusionRole::OverhangPerimeter
    )
}

#[inline]
pub fn is_internal_perimeter(role: ExtrusionRole) -> bool {
    role == ExtrusionRole::Perimeter
}

#[inline]
pub fn is_external_perimeter(role: ExtrusionRole) -> bool {
    role == ExtrusionRole::ExternalPerimeter
}

#[inline]
pub fn is_infill(role: ExtrusionRole) -> bool {
    matches!(
        role,
        ExtrusionRole::BridgeInfill
            | ExtrusionRole::InternalBridgeInfill
            | ExtrusionRole::InternalInfill
            | ExtrusionRole::SolidInfill
            | ExtrusionRole::TopSolidInfill
            | ExtrusionRole::BottomSurface
            | ExtrusionRole::Ironing
    )
}

#[inline]
pub fn is_top_surface(role: ExtrusionRole) -> bool {
    role == ExtrusionRole::TopSolidInfill
}

#[inline]
pub fn is_solid_infill(role: ExtrusionRole) -> bool {
    matches!(
        role,
        ExtrusionRole::BridgeInfill
            | ExtrusionRole::InternalBridgeInfill
            | ExtrusionRole::SolidInfill
            | ExtrusionRole::TopSolidInfill
            | ExtrusionRole::BottomSurface
            | ExtrusionRole::Ironing
    )
}

#[inline]
pub fn is_bridge(role: ExtrusionRole) -> bool {
    matches!(
        role,
        ExtrusionRole::BridgeInfill | ExtrusionRole::InternalBridgeInfill | ExtrusionRole::OverhangPerimeter
    )
}

/// `ExtrusionEntity::role_to_string`. These are the untranslated `L("...")`
/// strings, i.e. exactly what is written after `;TYPE:` / `; FEATURE: `.
pub fn role_to_string(role: ExtrusionRole) -> &'static str {
    match role {
        ExtrusionRole::None => "Undefined",
        ExtrusionRole::Perimeter => "Inner wall",
        ExtrusionRole::ExternalPerimeter => "Outer wall",
        ExtrusionRole::OverhangPerimeter => "Overhang wall",
        ExtrusionRole::InternalInfill => "Sparse infill",
        ExtrusionRole::SolidInfill => "Internal solid infill",
        ExtrusionRole::TopSolidInfill => "Top surface",
        ExtrusionRole::BottomSurface => "Bottom surface",
        ExtrusionRole::Ironing => "Ironing",
        ExtrusionRole::BridgeInfill => "Bridge",
        ExtrusionRole::InternalBridgeInfill => "Internal Bridge",
        ExtrusionRole::GapFill => "Gap infill",
        ExtrusionRole::Skirt => "Skirt",
        ExtrusionRole::Brim => "Brim",
        ExtrusionRole::SupportMaterial => "Support",
        ExtrusionRole::SupportMaterialInterface => "Support interface",
        ExtrusionRole::SupportTransition => "Support transition",
        ExtrusionRole::WipeTower => "Prime tower",
        ExtrusionRole::Custom => "Custom",
        ExtrusionRole::Mixed => "Multiple",
        ExtrusionRole::Count => {
            debug_assert!(false);
            ""
        }
    }
}

/// `ExtrusionEntity::string_to_role`.
pub fn string_to_role(role: &str) -> ExtrusionRole {
    match role {
        "Inner wall" => ExtrusionRole::Perimeter,
        "Outer wall" => ExtrusionRole::ExternalPerimeter,
        "Overhang wall" => ExtrusionRole::OverhangPerimeter,
        "Sparse infill" => ExtrusionRole::InternalInfill,
        "Internal solid infill" => ExtrusionRole::SolidInfill,
        "Top surface" => ExtrusionRole::TopSolidInfill,
        "Bottom surface" => ExtrusionRole::BottomSurface,
        "Ironing" => ExtrusionRole::Ironing,
        "Bridge" => ExtrusionRole::BridgeInfill,
        "Internal Bridge" => ExtrusionRole::InternalBridgeInfill,
        "Gap infill" => ExtrusionRole::GapFill,
        "Skirt" => ExtrusionRole::Skirt,
        "Brim" => ExtrusionRole::Brim,
        "Support" => ExtrusionRole::SupportMaterial,
        "Support interface" => ExtrusionRole::SupportMaterialInterface,
        "Support transition" => ExtrusionRole::SupportTransition,
        "Prime tower" => ExtrusionRole::WipeTower,
        "Custom" => ExtrusionRole::Custom,
        "Multiple" => ExtrusionRole::Mixed,
        _ => ExtrusionRole::None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn role_string_round_trip() {
        for r in ExtrusionRole::ALL {
            if r == ExtrusionRole::None {
                continue;
            }
            assert_eq!(string_to_role(role_to_string(r)), r, "{r:?}");
        }
        assert_eq!(string_to_role("Undefined"), ExtrusionRole::None);
        assert_eq!(string_to_role("nonsense"), ExtrusionRole::None);
        assert_eq!(EXTRUSION_ROLE_COUNT, 20);
        assert_eq!(ExtrusionRole::from_index(2), ExtrusionRole::ExternalPerimeter);
    }

    #[test]
    fn predicates() {
        assert!(is_perimeter(ExtrusionRole::OverhangPerimeter));
        assert!(is_bridge(ExtrusionRole::OverhangPerimeter));
        assert!(!is_infill(ExtrusionRole::GapFill));
        assert!(is_solid_infill(ExtrusionRole::Ironing));
        assert!(!is_solid_infill(ExtrusionRole::InternalInfill));
    }
}

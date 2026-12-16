//! Port of libslic3r/CustomGCode.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! Custom G-code items (colour change, pause, tool change, ...) placed at a
//! given print Z, plus the helpers used by the G-code processor and tool
//! ordering. The upstream `from_json` helpers use nlohmann::json; here they
//! are ported on top of `serde_json::Value`.

use std::cmp::Ordering;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum Type {
    ColorChange,
    PausePrint,
    ToolChange,
    Template,
    Custom,
    #[default]
    Unknown,
}

impl Type {
    pub fn from_str_name(s: &str) -> Type {
        match s {
            "ColorChange" => Type::ColorChange,
            "PausePrint" => Type::PausePrint,
            "ToolChange" => Type::ToolChange,
            "Template" => Type::Template,
            "Custom" => Type::Custom,
            _ => Type::Unknown,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Item {
    pub print_z: f64,
    pub type_: Type,
    /// Informative value for ColorChangeCode and ToolChangeCode
    /// "gcode" == ColorChangeCode   => M600 will be applied for "extruder" extruder
    /// "gcode" == ToolChangeCode    => for whole print tool will be switched to "extruder" extruder
    pub extruder: i32,
    /// if gcode is equal to PausePrintCode, this field is used for save a short
    /// message shown on Printer display
    pub color: String,
    /// this field is used for the extra data like:
    /// - G-code text for the Type::Custom
    /// - message text for the Type::PausePrint
    pub extra: String,
}

impl Item {
    pub fn new(
        print_z: f64,
        type_: Type,
        extruder: i32,
        color: impl Into<String>,
        extra: impl Into<String>,
    ) -> Self {
        Self {
            print_z,
            type_,
            extruder,
            color: color.into(),
            extra: extra.into(),
        }
    }

    /// `Item::from_json`. Missing keys leave the corresponding field at its default.
    pub fn from_json(j: &serde_json::Value) -> Item {
        let mut item = Item::default();
        if let Some(s) = j.get("type").and_then(|v| v.as_str()) {
            item.type_ = Type::from_str_name(s);
        }
        if let Some(z) = j.get("print_z").and_then(|v| v.as_f64()) {
            item.print_z = z;
        }
        if let Some(c) = j.get("color").and_then(|v| v.as_str()) {
            item.color = c.to_string();
        }
        if let Some(e) = j.get("extruder").and_then(|v| v.as_i64()) {
            item.extruder = e as i32;
        }
        if let Some(e) = j.get("extra").and_then(|v| v.as_str()) {
            item.extra = e.to_string();
        }
        item
    }

    /// `operator<`: ordered by `print_z` only.
    pub fn less(&self, rhs: &Item) -> bool {
        self.print_z < rhs.print_z
    }
}

impl PartialOrd for Item {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        self.print_z.partial_cmp(&other.print_z)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum Mode {
    #[default]
    Undef,
    /// Single extruder printer preset is selected
    SingleExtruder,
    /// Multiple extruder printer preset is selected, but this mode works just
    /// for Single extruder print (The same extruder is assigned to all
    /// ModelObjects and ModelVolumes).
    MultiAsSingle,
    /// Multiple extruder printer preset is selected
    MultiExtruder,
}

/// string analogue of custom_code_per_height mode
pub const SINGLE_EXTRUDER_MODE: &str = "SingleExtruder";
pub const MULTI_AS_SINGLE_MODE: &str = "MultiAsSingle";
pub const MULTI_EXTRUDER_MODE: &str = "MultiExtruder";

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Info {
    pub mode: Mode,
    pub gcodes: Vec<Item>,
}

impl Info {
    /// `Info::from_json`.
    pub fn from_json(j: &serde_json::Value) -> Info {
        let mut info = Info::default();
        let mode_str = j.get("mode").and_then(|v| v.as_str()).unwrap_or("");
        info.mode = match mode_str {
            SINGLE_EXTRUDER_MODE => Mode::SingleExtruder,
            MULTI_AS_SINGLE_MODE => Mode::MultiAsSingle,
            MULTI_EXTRUDER_MODE => Mode::MultiExtruder,
            _ => Mode::Undef,
        };
        if let Some(arr) = j.get("gcodes").and_then(|v| v.as_array()) {
            info.gcodes.reserve(arr.len());
            for jj in arr {
                info.gcodes.push(Item::from_json(jj));
            }
        }
        info
    }
}

/// If information for custom Gcode per print Z was imported from older Slicer,
/// mode will be undefined. So, we should set CustomGCode::Info.mode should be
/// updated considering code values from items.
pub fn check_mode_for_custom_gcode_per_print_z(info: &mut Info) {
    if info.mode != Mode::Undef {
        return;
    }

    let mut is_single_extruder = true;
    for item in &info.gcodes {
        if item.type_ == Type::ToolChange {
            info.mode = Mode::MultiAsSingle;
            return;
        }
        if item.type_ == Type::ColorChange && item.extruder > 1 {
            is_single_extruder = false;
        }
    }

    info.mode = if is_single_extruder {
        Mode::SingleExtruder
    } else {
        Mode::MultiExtruder
    };
}

/// Return pairs of <print_z, 1-based extruder ID> sorted by increasing print_z
/// from custom_gcode_per_print_z. print_z corresponds to the first layer
/// printed with the new extruder.
pub fn custom_tool_changes(custom_gcode_per_print_z: &Info, num_extruders: usize) -> Vec<(f64, u32)> {
    let mut custom_tool_changes = Vec::new();
    for custom_gcode in &custom_gcode_per_print_z.gcodes {
        if custom_gcode.type_ == Type::ToolChange {
            // If extruder count in PrinterSettings was changed, use default (0) extruder for extruders, more than num_extruders
            debug_assert!(custom_gcode.extruder >= 0);
            let extruder = if (custom_gcode.extruder as usize) > num_extruders {
                1u32
            } else {
                custom_gcode.extruder as u32
            };
            custom_tool_changes.push((custom_gcode.print_z, extruder));
        }
    }
    custom_tool_changes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_detection() {
        let mut info = Info {
            mode: Mode::Undef,
            gcodes: vec![Item::new(1.0, Type::ColorChange, 1, "#FFFFFF", "")],
        };
        check_mode_for_custom_gcode_per_print_z(&mut info);
        assert_eq!(info.mode, Mode::SingleExtruder);

        let mut info = Info {
            mode: Mode::Undef,
            gcodes: vec![Item::new(1.0, Type::ColorChange, 2, "#FFFFFF", "")],
        };
        check_mode_for_custom_gcode_per_print_z(&mut info);
        assert_eq!(info.mode, Mode::MultiExtruder);

        let mut info = Info {
            mode: Mode::Undef,
            gcodes: vec![Item::new(1.0, Type::ToolChange, 2, "", "")],
        };
        check_mode_for_custom_gcode_per_print_z(&mut info);
        assert_eq!(info.mode, Mode::MultiAsSingle);
    }

    #[test]
    fn tool_changes_and_json() {
        let j: serde_json::Value = serde_json::from_str(
            r#"{"mode":"MultiAsSingle","gcodes":[{"type":"ToolChange","print_z":2.5,"color":"","extruder":3},
                {"type":"ToolChange","print_z":5.0,"color":"","extruder":1,"extra":"x"}]}"#,
        )
        .unwrap();
        let info = Info::from_json(&j);
        assert_eq!(info.mode, Mode::MultiAsSingle);
        assert_eq!(info.gcodes[1].extra, "x");
        let tc = custom_tool_changes(&info, 2);
        assert_eq!(tc, vec![(2.5, 1), (5.0, 1)]);
        let tc = custom_tool_changes(&info, 3);
        assert_eq!(tc, vec![(2.5, 3), (5.0, 1)]);
    }
}

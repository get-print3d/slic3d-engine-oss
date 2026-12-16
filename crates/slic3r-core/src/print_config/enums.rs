//! Port of the configuration enums of libslic3r/PrintConfig.{hpp,cpp}
//! (OrcaSlicer v2.3.2), together with their `get_enum_values()` string maps.
//!
//! Each `s_keys_map_XXX` table upstream is reproduced verbatim, including key
//! spelling, ordering and duplicate keys - these strings are the profile-file
//! contract. Variant names are the upstream enumerators without their Hungarian
//! prefix (`smsTreeSlim` -> `SupportMaterialStyle::TreeSlim`); the discriminants
//! are unchanged, because they are what `ConfigOptionEnum<T>::serialize()` maps
//! back to strings.
//!
//! SLA-only enums are not ported (see AGENTS.md rule 5).

use crate::config::{ConfigEnum, EnumMap, ForwardCompatibilitySubstitutionRule, PrinterTechnology};

macro_rules! define_config_enum {
    (
        $(#[$meta:meta])*
        $name:ident {
            $($variant:ident = $val:expr),+ $(,)?
        }
        keys = [ $($key:literal => $kv:ident),+ $(,)? ];
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        #[repr(i32)]
        pub enum $name {
            $($variant = $val),+
        }

        impl $name {
            /// Upstream `s_keys_map_*`.
            pub const KEYS: &'static [(&'static str, i32)] = &[ $(($key, $name::$kv as i32)),+ ];
        }

        impl ConfigEnum for $name {
            fn enum_map() -> &'static EnumMap {
                static M: EnumMap = EnumMap::new($name::KEYS);
                &M
            }
            fn from_i32(v: i32) -> Option<Self> {
                match v {
                    $(x if x == $name::$variant as i32 => Some($name::$variant),)+
                    _ => None,
                }
            }
            fn to_i32(self) -> i32 {
                self as i32
            }
        }
    };
}

// `PrinterTechnology` and `ForwardCompatibilitySubstitutionRule` live in config.rs
// (they are part of the Config.hpp layer), but their key maps are declared here
// with the other PrintConfig maps, exactly as upstream does.

impl PrinterTechnology {
    pub const KEYS: &'static [(&'static str, i32)] = &[("FFF", 0), ("SLA", 1)];
}
impl ConfigEnum for PrinterTechnology {
    fn enum_map() -> &'static EnumMap {
        static M: EnumMap = EnumMap::new(PrinterTechnology::KEYS);
        &M
    }
    fn from_i32(v: i32) -> Option<Self> {
        match v {
            0 => Some(PrinterTechnology::Fff),
            1 => Some(PrinterTechnology::Sla),
            2 => Some(PrinterTechnology::Unknown),
            3 => Some(PrinterTechnology::Any),
            _ => None,
        }
    }
    fn to_i32(self) -> i32 {
        match self {
            PrinterTechnology::Fff => 0,
            PrinterTechnology::Sla => 1,
            PrinterTechnology::Unknown => 2,
            PrinterTechnology::Any => 3,
        }
    }
}

impl ForwardCompatibilitySubstitutionRule {
    pub const KEYS: &'static [(&'static str, i32)] = &[("disable", 0), ("enable", 1), ("enable_silent", 2)];
}
impl ConfigEnum for ForwardCompatibilitySubstitutionRule {
    fn enum_map() -> &'static EnumMap {
        static M: EnumMap = EnumMap::new(ForwardCompatibilitySubstitutionRule::KEYS);
        &M
    }
    fn from_i32(v: i32) -> Option<Self> {
        use ForwardCompatibilitySubstitutionRule::*;
        match v {
            0 => Some(Disable),
            1 => Some(Enable),
            2 => Some(EnableSilent),
            3 => Some(EnableSystemSilent),
            4 => Some(EnableSilentDisableSystem),
            _ => None,
        }
    }
    fn to_i32(self) -> i32 {
        use ForwardCompatibilitySubstitutionRule::*;
        match self {
            Disable => 0,
            Enable => 1,
            EnableSilent => 2,
            EnableSystemSilent => 3,
            EnableSilentDisableSystem => 4,
        }
    }
}

define_config_enum! {
    /// `GCodeFlavor`
    GCodeFlavor {
        MarlinLegacy = 0,
        Klipper = 1,
        RepRapFirmware = 2,
        MarlinFirmware = 3,
        RepRapSprinter = 4,
        Repetier = 5,
        Teacup = 6,
        MakerWare = 7,
        Sailfish = 8,
        Mach3 = 9,
        Machinekit = 10,
        Smoothie = 11,
        NoExtrusion = 12,
    }
    keys = [
        "marlin" => MarlinLegacy,
        "reprap" => RepRapSprinter,
        "reprapfirmware" => RepRapFirmware,
        "repetier" => Repetier,
        "teacup" => Teacup,
        "makerware" => MakerWare,
        "marlin2" => MarlinFirmware,
        "sailfish" => Sailfish,
        "klipper" => Klipper,
        "smoothie" => Smoothie,
        "mach3" => Mach3,
        "machinekit" => Machinekit,
        "no-extrusion" => NoExtrusion,
    ];
}

define_config_enum! {
    /// `PrintHostType`
    PrintHostType {
        PrusaLink = 0,
        PrusaConnect = 1,
        OctoPrint = 2,
        Duet = 3,
        FlashAir = 4,
        AstroBox = 5,
        Repetier = 6,
        Mks = 7,
        Esp3d = 8,
        CrealityPrint = 9,
        Obico = 10,
        Flashforge = 11,
        SimplyPrint = 12,
        ElegooLink = 13,
    }
    keys = [
        "prusalink" => PrusaLink,
        "prusaconnect" => PrusaConnect,
        "octoprint" => OctoPrint,
        "crealityprint" => CrealityPrint,
        "duet" => Duet,
        "flashair" => FlashAir,
        "astrobox" => AstroBox,
        "repetier" => Repetier,
        "mks" => Mks,
        "esp3d" => Esp3d,
        "obico" => Obico,
        "flashforge" => Flashforge,
        "simplyprint" => SimplyPrint,
        "elegoolink" => ElegooLink,
    ];
}

define_config_enum! {
    /// `AuthorizationType`
    AuthorizationType {
        KeyPassword = 0,
        UserPassword = 1,
    }
    keys = [
        "key" => KeyPassword,
        "user" => UserPassword,
    ];
}

define_config_enum! {
    /// `BedTempFormula`
    BedTempFormula {
        FirstFilament = 0,
        HighestTemp = 1,
    }
    keys = [
        "by_first_filament" => FirstFilament,
        "by_highest_temp" => HighestTemp,
    ];
}

define_config_enum! {
    /// `PowerLossRecoveryMode` (PrintConfig.hpp:111-116, OrcaSlicer v2.3.2).
    ///
    /// New in `5c547ea4a` / `7c91459c3`, the value of the new
    /// `enable_power_loss_recovery` printer option. It replaced a plain bool,
    /// and `PrintConfigDef::handle_legacy` migrates the old `0`/`1` text (see
    /// `print_config::legacy`).
    PowerLossRecoveryMode {
        PrinterConfiguration = 0,
        Enable = 1,
        Disable = 2,
    }
    keys = [
        "printer_configuration" => PrinterConfiguration,
        "enable" => Enable,
        "disable" => Disable,
    ];
}

define_config_enum! {
    /// `FuzzySkinType` (PrintConfig.hpp:38-45, OrcaSlicer v2.3.2).
    ///
    /// `DisabledFuzzy` (`disabled_fuzzy`) was appended in `b37f68d77` and is
    /// now `fuzzy_skin`'s default. The meaning of `None` changed with it:
    /// upstream relabelled it "Painted only" (`72db7fa4d`). `should_fuzzify`
    /// returns false for both, so an unpainted model is fuzzified by neither;
    /// the difference is in `Print::apply`, where a fuzzy-skin-painted region
    /// is promoted to [`FuzzySkinType::All`] unless the value is
    /// `DisabledFuzzy` (see `print::apply`).
    FuzzySkinType {
        None = 0,
        External = 1,
        All = 2,
        AllWalls = 3,
        DisabledFuzzy = 4,
    }
    keys = [
        "none" => None,
        "external" => External,
        "all" => All,
        "allwalls" => AllWalls,
        "disabled_fuzzy" => DisabledFuzzy,
    ];
}

define_config_enum! {
    /// `WipeTowerType` (PrintConfig.hpp:61-64, OrcaSlicer v2.3.2).
    ///
    /// New in `d58d9be07`, the value of the new `wipe_tower_type` printer
    /// option, which replaced vendor sniffing as the way the exporter chooses
    /// between the BBL `WipeTower` generator and the Prusa `WipeTower2` one.
    /// `Type2` is the default. **The selection itself is not ported here** --
    /// `print::wipe_tower` and `gcode::export::wipe_tower_integration` still
    /// choose on vendor; see `docs/PIN_V232_DELTA.md` item 3.
    WipeTowerType {
        Type1 = 0,
        Type2 = 1,
    }
    keys = [
        "type1" => Type1,
        "type2" => Type2,
    ];
}

define_config_enum! {
    /// `NoiseType`
    NoiseType {
        Classic = 0,
        Perlin = 1,
        Billow = 2,
        RidgedMulti = 3,
        Voronoi = 4,
    }
    keys = [
        "classic" => Classic,
        "perlin" => Perlin,
        "billow" => Billow,
        "ridgedmulti" => RidgedMulti,
        "voronoi" => Voronoi,
    ];
}

define_config_enum! {
    /// `FuzzySkinMode`
    FuzzySkinMode {
        Displacement = 0,
        Extrusion = 1,
        Combined = 2,
    }
    keys = [
        "displacement" => Displacement,
        "extrusion" => Extrusion,
        "combined" => Combined,
    ];
}

define_config_enum! {
    /// `InfillPattern`. `ipCount` is the sentinel and has no key.
    InfillPattern {
        Monotonic = 0,
        MonotonicLine = 1,
        Rectilinear = 2,
        AlignedRectilinear = 3,
        ZigZag = 4,
        CrossZag = 5,
        LockedZag = 6,
        Line = 7,
        Grid = 8,
        Triangles = 9,
        Stars = 10,
        Cubic = 11,
        AdaptiveCubic = 12,
        QuarterCubic = 13,
        SupportCubic = 14,
        Lightning = 15,
        Honeycomb = 16,
        Honeycomb3D = 17,
        LateralHoneycomb = 18,
        LateralLattice = 19,
        CrossHatch = 20,
        TpmsD = 21,
        TpmsFk = 22,
        Gyroid = 23,
        Concentric = 24,
        HilbertCurve = 25,
        ArchimedeanChords = 26,
        OctagramSpiral = 27,
        SupportBase = 28,
        ConcentricInternal = 29,
        Count = 30,
    }
    keys = [
        "monotonic" => Monotonic,
        "monotonicline" => MonotonicLine,
        "rectilinear" => Rectilinear,
        "alignedrectilinear" => AlignedRectilinear,
        "zigzag" => ZigZag,
        "crosszag" => CrossZag,
        "lockedzag" => LockedZag,
        "line" => Line,
        "grid" => Grid,
        "triangles" => Triangles,
        "tri-hexagon" => Stars,
        "cubic" => Cubic,
        "adaptivecubic" => AdaptiveCubic,
        "quartercubic" => QuarterCubic,
        "supportcubic" => SupportCubic,
        "lightning" => Lightning,
        "honeycomb" => Honeycomb,
        "3dhoneycomb" => Honeycomb3D,
        "lateral-honeycomb" => LateralHoneycomb,
        "lateral-lattice" => LateralLattice,
        "crosshatch" => CrossHatch,
        "tpmsd" => TpmsD,
        "tpmsfk" => TpmsFk,
        "gyroid" => Gyroid,
        "concentric" => Concentric,
        "hilbertcurve" => HilbertCurve,
        "archimedeanchords" => ArchimedeanChords,
        "octagramspiral" => OctagramSpiral,
    ];
}

define_config_enum! {
    /// `IroningType`
    IroningType {
        NoIroning = 0,
        TopSurfaces = 1,
        TopmostOnly = 2,
        AllSolid = 3,
        Count = 4,
    }
    keys = [
        "no ironing" => NoIroning,
        "top" => TopSurfaces,
        "topmost" => TopmostOnly,
        "solid" => AllSolid,
    ];
}

define_config_enum! {
    /// `WallInfillOrder`. Upstream lists `inner-outer-inner wall/infill` twice; a
    /// `std::map` keeps the first insertion, and so does [`EnumMap::value_of`].
    WallInfillOrder {
        InnerOuterInfill = 0,
        OuterInnerInfill = 1,
        InfillInnerOuter = 2,
        InfillOuterInner = 3,
        InnerOuterInnerInfill = 4,
        Count = 5,
    }
    keys = [
        "inner wall/outer wall/infill" => InnerOuterInfill,
        "outer wall/inner wall/infill" => OuterInnerInfill,
        "inner-outer-inner wall/infill" => InnerOuterInnerInfill,
        "infill/inner wall/outer wall" => InfillInnerOuter,
        "infill/outer wall/inner wall" => InfillOuterInner,
    ];
}

define_config_enum! {
    /// `WallSequence`
    WallSequence {
        InnerOuter = 0,
        OuterInner = 1,
        InnerOuterInner = 2,
        Count = 3,
    }
    keys = [
        "inner wall/outer wall" => InnerOuter,
        "outer wall/inner wall" => OuterInner,
        "inner-outer-inner wall" => InnerOuterInner,
    ];
}

define_config_enum! {
    /// `WallDirection`
    WallDirection {
        Auto = 0,
        CounterClockwise = 1,
        Clockwise = 2,
        Count = 3,
    }
    keys = [
        "auto" => Auto,
        "ccw" => CounterClockwise,
        "cw" => Clockwise,
    ];
}

define_config_enum! {
    /// `PrintSequence`
    PrintSequence {
        ByLayer = 0,
        ByObject = 1,
        ByDefault = 2,
        Count = 3,
    }
    keys = [
        "by layer" => ByLayer,
        "by object" => ByObject,
    ];
}

define_config_enum! {
    /// `PrintOrder`
    PrintOrder {
        Default = 0,
        AsObjectList = 1,
        Count = 2,
    }
    keys = [
        "default" => Default,
        "as_obj_list" => AsObjectList,
    ];
}

define_config_enum! {
    /// `SlicingMode`
    SlicingMode {
        Regular = 0,
        EvenOdd = 1,
        CloseHoles = 2,
    }
    keys = [
        "regular" => Regular,
        "even_odd" => EvenOdd,
        "close_holes" => CloseHoles,
    ];
}

define_config_enum! {
    /// `SupportMaterialPattern`
    SupportMaterialPattern {
        Default = 0,
        Rectilinear = 1,
        RectilinearGrid = 2,
        Honeycomb = 3,
        Lightning = 4,
        None = 5,
    }
    keys = [
        "rectilinear" => Rectilinear,
        "rectilinear-grid" => RectilinearGrid,
        "honeycomb" => Honeycomb,
        "lightning" => Lightning,
        "default" => Default,
        "hollow" => None,
    ];
}

define_config_enum! {
    /// `SupportMaterialStyle` (PrintConfig.hpp:167-169, OrcaSlicer v2.3.2).
    ///
    /// **Renumbered in `5c9f6a82f`**: `smsTreeOrganic` moved from 6 to 3 and
    /// the three other tree styles shifted up to 4/5/6. The key strings did
    /// not move, so profile text round-trips the same either way, and no
    /// upstream code orders these (`is_tree()` takes a `SupportType`, not a
    /// style), so the renumbering is inert upstream. It is reproduced because
    /// the discriminant is the integer `ConfigOption::Enum` stores.
    SupportMaterialStyle {
        Default = 0,
        Grid = 1,
        Snug = 2,
        TreeOrganic = 3,
        TreeSlim = 4,
        TreeStrong = 5,
        TreeHybrid = 6,
    }
    keys = [
        "default" => Default,
        "grid" => Grid,
        "snug" => Snug,
        "organic" => TreeOrganic,
        "tree_slim" => TreeSlim,
        "tree_strong" => TreeStrong,
        "tree_hybrid" => TreeHybrid,
    ];
}

define_config_enum! {
    /// `SupportMaterialInterfacePattern`
    SupportMaterialInterfacePattern {
        Auto = 0,
        Rectilinear = 1,
        Concentric = 2,
        RectilinearInterlaced = 3,
        Grid = 4,
    }
    keys = [
        "auto" => Auto,
        "rectilinear" => Rectilinear,
        "concentric" => Concentric,
        "rectilinear_interlaced" => RectilinearInterlaced,
        "grid" => Grid,
    ];
}

define_config_enum! {
    /// `SupportType`
    SupportType {
        NormalAuto = 0,
        TreeAuto = 1,
        Normal = 2,
        Tree = 3,
    }
    keys = [
        "normal(auto)" => NormalAuto,
        "tree(auto)" => TreeAuto,
        "normal(manual)" => Normal,
        "tree(manual)" => Tree,
    ];
}

impl SupportType {
    /// `is_tree()`
    pub fn is_tree(self) -> bool {
        matches!(self, SupportType::TreeAuto | SupportType::Tree)
    }
    /// `is_tree_slim()`
    pub fn is_tree_slim(self, style: SupportMaterialStyle) -> bool {
        self.is_tree() && style == SupportMaterialStyle::TreeSlim
    }
    /// `is_auto()`
    pub fn is_auto(self) -> bool {
        matches!(self, SupportType::NormalAuto | SupportType::TreeAuto)
    }
}

define_config_enum! {
    /// `SeamPosition`
    SeamPosition {
        Nearest = 0,
        Aligned = 1,
        AlignedBack = 2,
        Rear = 3,
        Random = 4,
    }
    keys = [
        "nearest" => Nearest,
        "aligned" => Aligned,
        "aligned_back" => AlignedBack,
        "back" => Rear,
        "random" => Random,
    ];
}

define_config_enum! {
    /// `SeamScarfType`
    SeamScarfType {
        None = 0,
        External = 1,
        All = 2,
    }
    keys = [
        "none" => None,
        "external" => External,
        "all" => All,
    ];
}

define_config_enum! {
    /// `EnsureVerticalShellThickness`
    EnsureVerticalShellThickness {
        None = 0,
        CriticalOnly = 1,
        Moderate = 2,
        All = 3,
    }
    keys = [
        "none" => None,
        "ensure_critical_only" => CriticalOnly,
        "ensure_moderate" => Moderate,
        "ensure_all" => All,
    ];
}

define_config_enum! {
    /// `InternalBridgeFilter`
    InternalBridgeFilter {
        Disabled = 0,
        Limited = 1,
        Nofilter = 2,
    }
    keys = [
        "disabled" => Disabled,
        "limited" => Limited,
        "nofilter" => Nofilter,
    ];
}

define_config_enum! {
    /// `EnableExtraBridgeLayer`
    EnableExtraBridgeLayer {
        Disabled = 0,
        ExternalBridgeOnly = 1,
        InternalBridgeOnly = 2,
        ApplyToAll = 3,
    }
    keys = [
        "disabled" => Disabled,
        "external_bridge_only" => ExternalBridgeOnly,
        "internal_bridge_only" => InternalBridgeOnly,
        "apply_to_all" => ApplyToAll,
    ];
}

define_config_enum! {
    /// `GapFillTarget`
    GapFillTarget {
        Everywhere = 0,
        TopBottom = 1,
        Nowhere = 2,
    }
    keys = [
        "everywhere" => Everywhere,
        "topbottom" => TopBottom,
        "nowhere" => Nowhere,
    ];
}

define_config_enum! {
    /// `BrimType`
    BrimType {
        AutoBrim = 0,
        Ear = 1,
        Painted = 2,
        OuterOnly = 3,
        InnerOnly = 4,
        OuterAndInner = 5,
        NoBrim = 6,
    }
    keys = [
        "no_brim" => NoBrim,
        "outer_only" => OuterOnly,
        "inner_only" => InnerOnly,
        "outer_and_inner" => OuterAndInner,
        "auto_brim" => AutoBrim,
        "brim_ears" => Ear,
        "painted" => Painted,
    ];
}

define_config_enum! {
    /// `TimelapseType`. The keys are "0"/"1" for backwards compatibility.
    TimelapseType {
        Traditional = 0,
        Smooth = 1,
    }
    keys = [
        "0" => Traditional,
        "1" => Smooth,
    ];
}

define_config_enum! {
    /// `SkirtType`
    SkirtType {
        Combined = 0,
        PerObject = 1,
    }
    keys = [
        "combined" => Combined,
        "perobject" => PerObject,
    ];
}

define_config_enum! {
    /// `DraftShield`
    DraftShield {
        Disabled = 0,
        Enabled = 1,
    }
    keys = [
        "disabled" => Disabled,
        "enabled" => Enabled,
    ];
}

define_config_enum! {
    /// `OverhangFanThreshold`
    OverhangFanThreshold {
        None = 0,
        Threshold1_4 = 1,
        Threshold2_4 = 2,
        Threshold3_4 = 3,
        Threshold4_4 = 4,
        Bridge = 5,
    }
    keys = [
        "0%" => None,
        "10%" => Threshold1_4,
        "25%" => Threshold2_4,
        "50%" => Threshold3_4,
        "75%" => Threshold4_4,
        "95%" => Bridge,
    ];
}

define_config_enum! {
    /// `BedType`
    BedType {
        Default = 0,
        Pc = 1,
        Ep = 2,
        Pei = 3,
        Pte = 4,
        Pct = 5,
        SuperTack = 6,
        Count = 7,
    }
    keys = [
        "Default Plate" => Default,
        "SuperTack Plate" => SuperTack,
        "Cool Plate" => Pc,
        "Engineering Plate" => Ep,
        "High Temp Plate" => Pei,
        "Textured PEI Plate" => Pte,
        "Textured Cool Plate" => Pct,
    ];
}

impl BedType {
    /// `bed_type_to_gcode_string()`
    pub fn to_gcode_string(self) -> &'static str {
        match self {
            BedType::SuperTack => "supertack_plate",
            BedType::Pc => "cool_plate",
            BedType::Pct => "textured_cool_plate",
            BedType::Ep => "eng_plate",
            BedType::Pei => "hot_plate",
            BedType::Pte => "textured_plate",
            _ => "unknown",
        }
    }
    /// `get_bed_temp_key()`
    pub fn bed_temp_key(self) -> &'static str {
        match self {
            BedType::SuperTack => "supertack_plate_temp",
            BedType::Pc => "cool_plate_temp",
            BedType::Pct => "textured_cool_plate_temp",
            BedType::Ep => "eng_plate_temp",
            BedType::Pei => "hot_plate_temp",
            BedType::Pte => "textured_plate_temp",
            _ => "",
        }
    }
    /// `get_bed_temp_1st_layer_key()`
    pub fn bed_temp_1st_layer_key(self) -> &'static str {
        match self {
            BedType::SuperTack => "supertack_plate_temp_initial_layer",
            BedType::Pc => "cool_plate_temp_initial_layer",
            BedType::Pct => "textured_cool_plate_temp_initial_layer",
            BedType::Ep => "eng_plate_temp_initial_layer",
            BedType::Pei => "hot_plate_temp_initial_layer",
            BedType::Pte => "textured_plate_temp_initial_layer",
            _ => "",
        }
    }
}

define_config_enum! {
    /// `LayerSeq`
    LayerSeq {
        Auto = 0,
        Customize = 1,
    }
    keys = [
        "Auto" => Auto,
        "Customize" => Customize,
    ];
}

define_config_enum! {
    /// `NozzleType` (CommonDefs.hpp:11-21, OrcaSlicer v2.3.2).
    ///
    /// `ntE3D` was inserted before `ntCount` in `104cbb7b9`, so `Count` is 6,
    /// not 5. `s_keys_map_NozzleType` and `nozzle_type`'s `enum_values` were
    /// *not* extended with it, so no profile or G-code text names `E3D`; only
    /// `PrintConfig.hpp`'s `NozzleTypeEumnToStr` / `NozzleTypeStrToEumn` (a
    /// GUI/device-info pair this port does not use) know the spelling.
    NozzleType {
        Undefine = 0,
        HardenedSteel = 1,
        StainlessSteel = 2,
        TungstenCarbide = 3,
        Brass = 4,
        E3D = 5,
        Count = 6,
    }
    keys = [
        "undefine" => Undefine,
        "hardened_steel" => HardenedSteel,
        "stainless_steel" => StainlessSteel,
        "tungsten_carbide" => TungstenCarbide,
        "brass" => Brass,
    ];
}

define_config_enum! {
    /// `PrinterStructure`
    PrinterStructure {
        Undefine = 0,
        CoreXY = 1,
        I3 = 2,
        Hbot = 3,
        Delta = 4,
    }
    keys = [
        "undefine" => Undefine,
        "corexy" => CoreXY,
        "i3" => I3,
        "hbot" => Hbot,
        "delta" => Delta,
    ];
}

define_config_enum! {
    /// `PerimeterGeneratorType`
    PerimeterGeneratorType {
        Classic = 0,
        Arachne = 1,
    }
    keys = [
        "classic" => Classic,
        "arachne" => Arachne,
    ];
}

define_config_enum! {
    /// `ZHopType`
    ZHopType {
        Auto = 0,
        Normal = 1,
        Slope = 2,
        Spiral = 3,
        Count = 4,
    }
    keys = [
        "Auto Lift" => Auto,
        "Normal Lift" => Normal,
        "Slope Lift" => Slope,
        "Spiral Lift" => Spiral,
    ];
}

define_config_enum! {
    /// `RetractLiftEnforceType`
    RetractLiftEnforceType {
        AllSurfaces = 0,
        TopOnly = 1,
        BottomOnly = 2,
        TopAndBottom = 3,
    }
    keys = [
        "All Surfaces" => AllSurfaces,
        "Top Only" => TopOnly,
        "Bottom Only" => BottomOnly,
        "Top and Bottom" => TopAndBottom,
    ];
}

define_config_enum! {
    /// `GCodeThumbnailsFormat`
    GCodeThumbnailsFormat {
        Png = 0,
        Jpg = 1,
        Qoi = 2,
        BttTft = 3,
        ColPic = 4,
    }
    keys = [
        "PNG" => Png,
        "JPG" => Jpg,
        "QOI" => Qoi,
        "BTT_TFT" => BttTft,
        "COLPIC" => ColPic,
    ];
}

define_config_enum! {
    /// `CounterboreHoleBridgingOption`
    CounterboreHoleBridgingOption {
        None = 0,
        Bridges = 1,
        Filled = 2,
    }
    keys = [
        "none" => None,
        "partiallybridge" => Bridges,
        "sacrificiallayer" => Filled,
    ];
}

define_config_enum! {
    /// `WipeTowerWallType`
    WipeTowerWallType {
        Rectangle = 0,
        Cone = 1,
        Rib = 2,
    }
    keys = [
        "rectangle" => Rectangle,
        "cone" => Cone,
        "rib" => Rib,
    ];
}

define_config_enum! {
    /// `ExtruderType`
    ExtruderType {
        DirectDrive = 0,
        Bowden = 1,
    }
    keys = [
        "Direct Drive" => DirectDrive,
        "Bowden" => Bowden,
    ];
}

define_config_enum! {
    /// `NozzleVolumeType`
    NozzleVolumeType {
        Standard = 0,
        HighFlow = 1,
    }
    keys = [
        "Standard" => Standard,
        "High Flow" => HighFlow,
    ];
}

define_config_enum! {
    /// `FilamentMapMode`
    FilamentMapMode {
        AutoForFlush = 0,
        AutoForMatch = 1,
        Manual = 2,
        Default = 3,
    }
    keys = [
        "Auto For Flush" => AutoForFlush,
        "Auto For Match" => AutoForMatch,
        "Manual" => Manual,
    ];
}

/// `LongRectrationLevel` (no config enum map; used as a plain int option).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum LongRetractionLevel {
    Disabled = 0,
    EnableMachine = 1,
    EnableFilament = 2,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ConfigEnum;

    #[test]
    fn enum_string_maps_round_trip() {
        assert_eq!(InfillPattern::from_config_str("grid"), Some(InfillPattern::Grid));
        assert_eq!(InfillPattern::Grid.to_config_str(), Some("grid"));
        assert_eq!(
            SupportMaterialStyle::from_config_str("tree_hybrid"),
            Some(SupportMaterialStyle::TreeHybrid)
        );
        assert_eq!(
            GCodeFlavor::from_config_str("marlin2"),
            Some(GCodeFlavor::MarlinFirmware)
        );
        assert_eq!(GCodeFlavor::MarlinLegacy.to_config_str(), Some("marlin"));
        assert_eq!(TimelapseType::from_config_str("1"), Some(TimelapseType::Smooth));
        assert_eq!(BedType::from_config_str("Cool Plate"), Some(BedType::Pc));
        assert_eq!(BedType::Pc.to_gcode_string(), "cool_plate");
        assert!(InfillPattern::from_config_str("nonexistent").is_none());
    }

    #[test]
    fn support_type_helpers() {
        assert!(SupportType::TreeAuto.is_tree());
        assert!(SupportType::TreeAuto.is_auto());
        assert!(!SupportType::Normal.is_tree());
        assert!(SupportType::Tree.is_tree_slim(SupportMaterialStyle::TreeSlim));
    }
}

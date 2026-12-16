//! Port of libslic3r/Support/SupportLayer.hpp (OrcaSlicer v2.3.2).
//!
//! `SupportGeneratorLayer` is the *scratch* layer type the support generators
//! work on; it carries far more detail than the [`crate::layer::SupportLayer`]
//! that ends up in the `PrintObject`.
//!
//! See the ownership notes in [`crate::support`]: upstream's `deque` pool plus
//! `std::vector<SupportGeneratorLayer*>` becomes
//! [`SupportGeneratorLayerStorage`] plus [`SupportGeneratorLayerId`] indices.

use std::cmp::Ordering;

use crate::clipper_utils::union_;
use crate::libslic3r::CoordF;
use crate::polygon::Polygons;

/// `SupporLayerType` (upstream's spelling of "Support", typo included).
///
/// Support layer type used by [`SupportGeneratorLayer`]. This type carries much
/// more detailed information about the support layer type than the final support
/// layers stored in a `PrintObject`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SupportGeneratorLayerType {
    #[default]
    Unknown = 0,
    /// Raft base layer, to be printed with the support material.
    RaftBase,
    /// Raft interface layer, to be printed with the support interface material.
    RaftInterface,
    /// Bottom contact layer placed over a top surface of an object. To be printed
    /// with a support interface material.
    BottomContact,
    /// Dense interface layer, to be printed with the support interface material.
    /// This layer is separated from an object by a `BottomContact` layer.
    BottomInterface,
    /// Sparse base support layer, to be printed with a support material.
    Base,
    /// Dense interface layer, to be printed with the support interface material.
    /// This layer is separated from an object with a `TopContact` layer.
    TopInterface,
    /// Top contact layer directly supporting an overhang. To be printed with a
    /// support interface material.
    TopContact,
    /// Some undecided type yet. It will turn into `Base` first, then it may turn
    /// into `BottomInterface` or `TopInterface`.
    Intermediate,
}

/// Upstream's `size_t(-1)` sentinel for `idx_object_layer_above` / `_below`.
pub const NO_OBJECT_LAYER: usize = usize::MAX;

/// `Slic3r::SupportGeneratorLayer`.
///
/// The three `std::unique_ptr<Polygons>` members become `Option<Polygons>`: the
/// null/non-null distinction is load bearing (`merge` and the interface
/// generators test `if (layer.contact_polygons)`), and an *empty but present*
/// `Polygons` is not the same thing as an absent one.
#[derive(Debug, Clone, Default)]
pub struct SupportGeneratorLayer {
    pub layer_type: SupportGeneratorLayerType,
    /// Z used for printing, in unscaled coordinates.
    pub print_z: CoordF,
    /// Bottom Z of this layer. For soluble layers `bottom_z + height == print_z`,
    /// otherwise `bottom_z + gap + height == print_z`.
    pub bottom_z: CoordF,
    /// Layer height in unscaled coordinates.
    pub height: CoordF,
    /// Index of a `PrintObject` `layer_id` supported by this layer. Set for top
    /// contact layers, [`NO_OBJECT_LAYER`] otherwise.
    pub idx_object_layer_above: usize,
    /// Index of a `PrintObject` `layer_id` which supports this layer. Set for
    /// bottom contact layers, [`NO_OBJECT_LAYER`] otherwise.
    pub idx_object_layer_below: usize,
    /// Use a bridging flow when printing this support layer.
    pub bridging: bool,

    /// Polygons to be filled by the support pattern.
    pub polygons: Polygons,
    /// Currently for the contact layers only.
    pub contact_polygons: Option<Polygons>,
    pub overhang_polygons: Option<Polygons>,
    /// Enforcers need to be propagated independently in case the "support on
    /// build plate only" option is enabled.
    pub enforcer_polygons: Option<Polygons>,
}

impl SupportGeneratorLayer {
    /// `SupportGeneratorLayer::reset()`.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `bool operator==(const SupportGeneratorLayer&)`.
    ///
    /// Upstream quirk, preserved: equality looks at `print_z`, `height` and
    /// `bridging` only — never at the polygons or the layer type. It is used to
    /// deduplicate layers that occupy the same Z slot.
    pub fn eq_slot(&self, other: &Self) -> bool {
        self.print_z == other.print_z && self.height == other.height && self.bridging == other.bridging
    }

    /// `bool operator<(const SupportGeneratorLayer&)`: lexicographically by an
    /// *increasing* `print_z` and a *decreasing* layer height, bridging layers
    /// first among equals.
    pub fn cmp_slot(&self, other: &Self) -> Ordering {
        if self.print_z < other.print_z {
            Ordering::Less
        } else if self.print_z == other.print_z {
            if self.height > other.height {
                Ordering::Less
            } else if self.height == other.height {
                // Bridging layers first.
                match (self.bridging, other.bridging) {
                    (true, false) => Ordering::Less,
                    (false, true) => Ordering::Greater,
                    _ => Ordering::Equal,
                }
            } else {
                Ordering::Greater
            }
        } else {
            Ordering::Greater
        }
    }

    /// `SupportGeneratorLayer::merge(SupportGeneratorLayer&&)`.
    ///
    /// `rhs` is reset to a default layer, exactly as upstream does, because the
    /// callers rely on the moved-from layer looking empty afterwards.
    pub fn merge(&mut self, rhs: &mut Self) {
        let mut joined = std::mem::take(&mut self.polygons);
        joined.extend(std::mem::take(&mut rhs.polygons));
        self.polygons = union_(&joined);
        merge_optional(&mut self.contact_polygons, &mut rhs.contact_polygons);
        merge_optional(&mut self.overhang_polygons, &mut rhs.overhang_polygons);
        merge_optional(&mut self.enforcer_polygons, &mut rhs.enforcer_polygons);
        rhs.reset();
    }

    /// `SupportGeneratorLayer::bottom_print_z()`.
    ///
    /// For the bridging flow `bottom_print_z` is above `bottom_z` to account for
    /// the vertical separation; for the non-bridging flow they are equal.
    #[inline]
    pub fn bottom_print_z(&self) -> CoordF {
        self.print_z - self.height
    }

    /// `SupportGeneratorLayer::extreme_z()`: used to sort the extremes of the
    /// top / bottom interface layers.
    #[inline]
    pub fn extreme_z(&self) -> CoordF {
        if self.layer_type == SupportGeneratorLayerType::TopContact {
            self.bottom_z
        } else {
            self.print_z
        }
    }
}

/// The `merge` lambda inside `SupportGeneratorLayer::merge`.
fn merge_optional(dst: &mut Option<Polygons>, src: &mut Option<Polygons>) {
    let dst_empty = dst.as_ref().map(|p| p.is_empty()).unwrap_or(true);
    if dst_empty {
        *dst = src.take();
    } else if let Some(s) = src.take() {
        if !s.is_empty() {
            let d = dst.as_mut().expect("dst is non-empty here");
            let mut joined = std::mem::take(d);
            joined.extend(s);
            *d = union_(&joined);
        }
    }
}

/// Index into a [`SupportGeneratorLayerStorage`], standing in for upstream's
/// `SupportGeneratorLayer*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SupportGeneratorLayerId(pub usize);

/// `SupportGeneratorLayersPtr` where upstream keeps `nullptr` holes.
pub type SupportGeneratorLayerIds = Vec<Option<SupportGeneratorLayerId>>;

/// `Slic3r::SupportGeneratorLayerStorage`.
///
/// Upstream backs this with a `Slic3r::deque` so that references stay valid
/// across pushes and guards it with a `tbb::spin_mutex` for the parallel
/// allocation path. Here the storage is a plain `Vec` and the handles are
/// indices, so growth cannot invalidate anything; the mutex disappears because
/// the parallel callers hand out per-thread storages and merge afterwards, or
/// take `&mut self`.
#[derive(Debug, Default)]
pub struct SupportGeneratorLayerStorage {
    storage: Vec<SupportGeneratorLayer>,
}

impl SupportGeneratorLayerStorage {
    pub fn new() -> Self {
        Self::default()
    }

    /// `SupportGeneratorLayerStorage::allocate_unguarded(layer_type)` and
    /// `allocate(layer_type)` — the two differ only in the spin lock upstream.
    pub fn allocate(&mut self, layer_type: SupportGeneratorLayerType) -> SupportGeneratorLayerId {
        let id = SupportGeneratorLayerId(self.storage.len());
        self.storage.push(SupportGeneratorLayer {
            layer_type,
            ..Default::default()
        });
        id
    }

    /// Allocate a layer already filled in.
    pub fn allocate_with(&mut self, layer: SupportGeneratorLayer) -> SupportGeneratorLayerId {
        let id = SupportGeneratorLayerId(self.storage.len());
        self.storage.push(layer);
        id
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.storage.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.storage.is_empty()
    }

    #[inline]
    pub fn get(&self, id: SupportGeneratorLayerId) -> &SupportGeneratorLayer {
        &self.storage[id.0]
    }

    #[inline]
    pub fn get_mut(&mut self, id: SupportGeneratorLayerId) -> &mut SupportGeneratorLayer {
        &mut self.storage[id.0]
    }

    /// Borrow two distinct layers at once (upstream simply holds two pointers).
    ///
    /// # Panics
    /// If `a == b`.
    pub fn get_two_mut(
        &mut self,
        a: SupportGeneratorLayerId,
        b: SupportGeneratorLayerId,
    ) -> (&mut SupportGeneratorLayer, &mut SupportGeneratorLayer) {
        assert_ne!(a, b, "get_two_mut with the same id twice");
        if a.0 < b.0 {
            let (lo, hi) = self.storage.split_at_mut(b.0);
            (&mut lo[a.0], &mut hi[0])
        } else {
            let (lo, hi) = self.storage.split_at_mut(a.0);
            (&mut hi[0], &mut lo[b.0])
        }
    }

    /// Append every layer of `other` and return the id remapping (old id ->
    /// new id), for the per-thread-storage merge pattern.
    pub fn append(&mut self, other: SupportGeneratorLayerStorage) -> Vec<SupportGeneratorLayerId> {
        let base = self.storage.len();
        let n = other.storage.len();
        self.storage.extend(other.storage);
        (0..n).map(|i| SupportGeneratorLayerId(base + i)).collect()
    }
}

/// `std::sort(layers.begin(), layers.end(), [](auto *l1, auto *l2) { return l1->print_z < l2->print_z; })`.
///
/// Rust's `sort_by` is stable and `std::sort` is not; see the note in
/// [`crate::support`].
pub fn sort_layers_by_print_z(ids: &mut [SupportGeneratorLayerId], storage: &SupportGeneratorLayerStorage) {
    ids.sort_by(|a, b| {
        storage
            .get(*a)
            .print_z
            .partial_cmp(&storage.get(*b).print_z)
            .unwrap_or(Ordering::Equal)
    });
}

/// `std::stable_sort` with the full `SupportGeneratorLayer::operator<`
/// (SupportCommon.cpp:1808, `layer_cache_item.overlapping`).
///
/// Upstream is a *stable* sort there, so `sort_by` is the faithful choice: two
/// layers that tie on print_z, height and the bridging flag keep the order the
/// caller built them in.
pub fn stable_sort_layers_slot_order(
    ids: &mut [SupportGeneratorLayerId],
    storage: &SupportGeneratorLayerStorage,
) {
    ids.sort_by(|a, b| storage.get(*a).cmp_slot(storage.get(*b)));
}

/// `std::sort` with the full `SupportGeneratorLayer::operator<`
/// (SupportCommon.cpp:1345, `layers_sorted`).
///
/// The same comparator as [`stable_sort_layers_slot_order`], but upstream uses
/// the *unstable* `std::sort` here, and the tie is reachable: nothing stops a
/// contact layer and an interface layer from sharing a print_z, a height and a
/// bridging flag, and the loop that follows walks `layers_sorted` in order and
/// assigns each entry to a slot of the support layer it lands in. `msvc_sort_by`
/// leaves such ties where the Windows build of OrcaSlicer 2.3.2 leaves them.
pub fn sort_layers_slot_order(ids: &mut [SupportGeneratorLayerId], storage: &SupportGeneratorLayerStorage) {
    crate::algorithm::msvc_sort::msvc_sort_by(ids, |a, b| {
        storage.get(*a).cmp_slot(storage.get(*b)) == Ordering::Less
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Point;
    use crate::polygon::Polygon;

    fn square(x: f64, y: f64, s: f64) -> Polygon {
        Polygon::from_points(vec![
            Point::new_scale(x, y),
            Point::new_scale(x + s, y),
            Point::new_scale(x + s, y + s),
            Point::new_scale(x, y + s),
        ])
    }

    fn layer(print_z: f64, height: f64, bridging: bool) -> SupportGeneratorLayer {
        SupportGeneratorLayer {
            print_z,
            height,
            bridging,
            ..Default::default()
        }
    }

    /// Upstream quirk: `operator<` orders by increasing `print_z`, then by
    /// *decreasing* height, then bridging first.
    #[test]
    fn slot_order_is_z_up_height_down_bridging_first() {
        let mut st = SupportGeneratorLayerStorage::new();
        let a = st.allocate_with(layer(1.0, 0.2, false));
        let b = st.allocate_with(layer(1.0, 0.4, false));
        let c = st.allocate_with(layer(0.5, 0.2, false));
        let d = st.allocate_with(layer(1.0, 0.2, true));
        let mut ids = vec![a, b, c, d];
        sort_layers_slot_order(&mut ids, &st);
        assert_eq!(ids, vec![c, b, d, a]);
    }

    #[test]
    fn eq_slot_ignores_polygons_and_type() {
        let mut a = layer(1.0, 0.2, false);
        let b = layer(1.0, 0.2, false);
        a.polygons.push(square(0., 0., 10.));
        a.layer_type = SupportGeneratorLayerType::TopContact;
        assert!(a.eq_slot(&b));
    }

    #[test]
    fn extreme_z_uses_bottom_z_for_top_contacts_only() {
        let mut l = layer(1.0, 0.2, false);
        l.bottom_z = 0.7;
        assert_eq!(l.extreme_z(), 1.0);
        l.layer_type = SupportGeneratorLayerType::TopContact;
        assert_eq!(l.extreme_z(), 0.7);
    }

    #[test]
    fn merge_unions_and_resets_the_source() {
        let mut a = layer(1.0, 0.2, false);
        let mut b = layer(1.0, 0.2, false);
        a.polygons.push(square(0., 0., 10.));
        b.polygons.push(square(5., 0., 10.));
        b.contact_polygons = Some(vec![square(0., 0., 4.)]);
        a.merge(&mut b);
        // The two squares overlap, so the union is a single polygon.
        assert_eq!(a.polygons.len(), 1);
        assert!(a.contact_polygons.is_some());
        assert_eq!(b.print_z, 0.0);
        assert!(b.polygons.is_empty());
        assert!(b.contact_polygons.is_none());
    }

    #[test]
    fn merge_optional_keeps_an_absent_source_absent() {
        let mut a = layer(1.0, 0.2, false);
        let mut b = layer(1.0, 0.2, false);
        a.merge(&mut b);
        assert!(a.contact_polygons.is_none());
    }

    #[test]
    fn get_two_mut_works_in_both_orders() {
        let mut st = SupportGeneratorLayerStorage::new();
        let a = st.allocate(SupportGeneratorLayerType::Base);
        let b = st.allocate(SupportGeneratorLayerType::TopContact);
        {
            let (x, y) = st.get_two_mut(a, b);
            x.print_z = 1.0;
            y.print_z = 2.0;
        }
        {
            let (x, y) = st.get_two_mut(b, a);
            assert_eq!(x.print_z, 2.0);
            assert_eq!(y.print_z, 1.0);
        }
    }
}

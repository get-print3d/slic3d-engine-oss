//! Port of libslic3r/Format/STL.{hpp,cpp} (OrcaSlicer v2.3.2): STL import and export
//! at the [`TriangleMesh`] level, on top of the `slic3r-admesh` reader/writer.
//!
//! Upstream `load_stl(path, Model*, object_name, stlFn, custom_header_length)` folds the
//! mesh into a `Model`; `Model` is not ported, so [`load_stl`] returns the repaired
//! [`TriangleMesh`] plus the object name upstream would have used, and the caller adds it
//! to whatever container it has. The `ImportstlProgressFn` progress callback and the
//! `custom_header_length` argument are carried through to the admesh reader.
//!
//! `store_stl(path, ModelObject*, bool)` and `store_stl(path, Model*, bool)` are not
//! ported for the same reason: both merely call `->mesh()` and forward to the
//! `TriangleMesh` overload, which is [`store_stl`].

use std::path::Path;

use crate::libslic3r::SlicingError;
use crate::triangle_mesh::TriangleMesh;

/// The path separator upstream splits the object name on (`DIR_SEPARATOR`).
#[cfg(windows)]
const DIR_SEPARATOR: char = '\\';
#[cfg(not(windows))]
const DIR_SEPARATOR: char = '/';

/// What `load_stl` produces: upstream calls
/// `model->add_object(object_name.c_str(), path, std::move(mesh))`.
#[derive(Clone, Debug)]
pub struct LoadedStl {
    /// The repaired mesh.
    pub mesh: TriangleMesh,
    /// The object name: the caller-supplied one, else the file name of `path`.
    pub object_name: String,
}

/// `load_stl(path, Model*, object_name, stlFn, custom_header_length)`.
///
/// Reads the file, runs the admesh repair chain and returns the mesh together with the
/// object name. Fails when the file cannot be read (upstream `return false`) or when the
/// resulting mesh is empty ("This STL file couldn't be read because it's empty").
pub fn load_stl(path: impl AsRef<Path>, object_name_in: Option<&str>) -> Result<LoadedStl, SlicingError> {
    let path = path.as_ref();
    let mesh = TriangleMesh::read_stl_file(path, true)?;
    if mesh.is_empty() {
        return Err(SlicingError::runtime(
            "This STL file couldn't be read because it's empty.",
        ));
    }

    let object_name = match object_name_in {
        Some(name) => name.to_string(),
        None => {
            let s = path.to_string_lossy();
            match s.rfind(DIR_SEPARATOR) {
                Some(i) => s[i + 1..].to_string(),
                None => s.into_owned(),
            }
        }
    };

    Ok(LoadedStl { mesh, object_name })
}

/// `store_stl(path, TriangleMesh*, bool binary)`.
///
/// Upstream ignores the writer's return value and always returns `true`; here a write
/// failure is reported.
pub fn store_stl(path: impl AsRef<Path>, mesh: &TriangleMesh, binary: bool) -> Result<(), SlicingError> {
    if binary {
        mesh.write_binary(path)
    } else {
        mesh.write_ascii(path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::triangle_mesh::its_make_cube;

    fn scratch(name: &str) -> std::path::PathBuf {
        let mut p = std::env::temp_dir();
        p.push(format!("slic3d_engine_test_{name}"));
        p
    }

    /// Adapted from tests/libslic3r/test_stl.cpp: a 20 mm box round-trips with the right
    /// size. Upstream reads fixture files (umlauts in the path, LF / CRLF ASCII variants,
    /// a nonstandard file with infinite normals) from `tests/data/test_stl`, which is not
    /// vendored here; the ASCII and binary readers themselves are covered by
    /// `slic3r-admesh`'s own tests, so this checks the `TriangleMesh` layer on top.
    #[test]
    fn store_and_load_a_20mm_box_binary() {
        let path = scratch("20mmbox_bin.stl");
        let mesh = TriangleMesh::from_its(its_make_cube(20.0, 20.0, 20.0));
        store_stl(&path, &mesh, true).unwrap();

        let loaded = load_stl(&path, None).unwrap();
        let size = loaded.mesh.size();
        assert!((size.x - 20.0).abs() < 1e-4);
        assert!((size.y - 20.0).abs() < 1e-4);
        assert!((size.z - 20.0).abs() < 1e-4);
        assert_eq!(loaded.mesh.facets_count(), 12);
        assert_eq!(loaded.object_name, path.file_name().unwrap().to_string_lossy());
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn store_and_load_a_20mm_box_ascii() {
        let path = scratch("20mmbox_ascii.stl");
        let mesh = TriangleMesh::from_its(its_make_cube(20.0, 20.0, 20.0));
        store_stl(&path, &mesh, false).unwrap();

        let loaded = load_stl(&path, Some("cube")).unwrap();
        let size = loaded.mesh.size();
        assert!((size.x - 20.0).abs() < 1e-4);
        assert!((size.y - 20.0).abs() < 1e-4);
        assert!((size.z - 20.0).abs() < 1e-4);
        assert_eq!(loaded.object_name, "cube");
        let _ = std::fs::remove_file(&path);
    }
}

//! Hardening shared by the two 3MF readers. **Not a port** — upstream has no counterpart.
//!
//! This engine runs as a separate CLI process on uploaded customer files, so every `.3mf` it
//! opens is attacker-controlled input and the two readers' zip handling is the outermost
//! attack surface. Upstream (`Format/3mf.cpp`, `Format/bbs_3mf.cpp`) opens the container with
//! miniz and reads whatever it finds: there is no bound on the decompressed size, on the
//! number of entries, or on how much memory one entry may claim. In a GUI that is a crash the
//! user caused for themselves; in a headless service it is a remote OOM.
//!
//! Everything here is therefore local policy, with upstream's own behaviour kept wherever it
//! does not cost safety:
//!
//! * [`Limits`] rejects an archive before it can exhaust the machine;
//! * [`is_unsafe_entry_name`] is upstream's path-traversal guard (the "Pathes ending with .."
//!   filter in `bbs_3mf.cpp`'s classification loop), plus absolute paths, applied to **both**
//!   readers rather than only the BBS one;
//! * nothing is ever extracted to disk, here or in either reader, so the traversal guard is
//!   defence in depth rather than the only thing standing between a `../` and the filesystem.
//!
//! ## Why these limits
//!
//! The numbers come from the 457-archive survey in `docs/PROJECT_3MF.md` — every `.3mf` on
//! the owner's machine, re-measured for this change. A limit that rejects a legitimate
//! project is worse than no limit, so each is set clear of the largest real file seen:
//!
//! | measured over 457 real archives | value | limit here | headroom |
//! |---|---:|---:|---:|
//! | total uncompressed bytes, largest archive (`deadpool_mask.3mf`, 57 entries) | 909 MB | 2 GiB | 2.4x |
//! | total uncompressed bytes, median / 99th percentile | 12 MB / 442 MB | | 180x / 4.9x |
//! | single entry, largest (one 453 MB `3D/Objects/*.model`) | 453 MB | 1 GiB | 2.4x |
//! | entries in one archive, most (a 214-entry tourbillon kit) | 214 | 4096 | 19x |
//! | deflate ratio, largest observed on a real file | 13.4x | — | — |
//! | entry names over all 457 archives, and how many the traversal guard refuses | 13 746 / **0** | — | — |
//!
//! Deflate's worst case is about 1032:1, so without the total cap a 4 MB upload decompresses
//! to 4 GB; with it, the same upload is refused after the central directory is read and
//! before a single byte is inflated. The entry-count cap is the cheapest of the three and the
//! one that bounds the per-entry bookkeeping both readers do (`entry_names`, and
//! `find_entry`'s linear scan over it).
//!
//! ## Declared sizes are not evidence
//!
//! A zip's uncompressed sizes live in the central directory and in each local header, i.e. in
//! the attacker's gift. They are checked up front because that rejects the obvious bomb
//! without inflating anything, and then checked again **against the bytes actually produced**
//! while each entry is read, because a liar declares one byte and streams a gigabyte. The
//! same reasoning applies to the read buffer: both readers used to size it with
//! `Vec::with_capacity(entry.size())`, so a 200-byte archive that declares 4 GB got a 4 GB
//! allocation — and an allocation failure aborts the process rather than returning an error.
//! The capacity is clamped to [`PREALLOC_CLAMP`] and the vector is allowed to grow.

use std::io::{Read, Seek};
use std::path::Path;

use crate::libslic3r::SlicingError;

/// Most entries one archive may contain. 19x the largest real file's 214.
pub(crate) const MAX_ENTRIES: usize = 4096;

/// Most uncompressed bytes one entry may produce. 2.4x the largest real entry's 453 MB.
pub(crate) const MAX_ENTRY_BYTES: u64 = 1 << 30;

/// Most uncompressed bytes one archive may produce in total. 2.4x the largest real archive's
/// 909 MB.
pub(crate) const MAX_TOTAL_BYTES: u64 = 2 << 30;

/// How much of an entry's *declared* size may be pre-allocated before reading it. Beyond this
/// the buffer grows as the bytes arrive, which costs a handful of reallocations on the rare
/// 300 MB part file and makes a lied-about size cost nothing.
const PREALLOC_CLAMP: u64 = 64 << 20;

/// What one archive is allowed to cost. [`Limits::DEFAULT`] is the policy; the field form
/// exists so a test can drive the same code with limits small enough to hit with a
/// kilobyte-sized hostile archive instead of a gigabyte-sized one.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Limits {
    pub(crate) entries: usize,
    pub(crate) entry_bytes: u64,
    pub(crate) total_bytes: u64,
}

impl Limits {
    pub(crate) const DEFAULT: Limits = Limits {
        entries: MAX_ENTRIES,
        entry_bytes: MAX_ENTRY_BYTES,
        total_bytes: MAX_TOTAL_BYTES,
    };
}

/// Entry names a reader must not touch.
///
/// The first four cases are upstream's, from the loop in `bbs_3mf.cpp` that classifies the
/// remaining entries: `/../` anywhere, a leading `../`, a trailing `/..` and a bare `..`. The
/// last two are local — an absolute path (`/etc/passwd`, or a Windows `C:/…` once backslashes
/// are folded to slashes) has no business in an OPC container, and `3mf.cpp`'s reader, which
/// this port now routes PrusaSlicer-family files to, had no guard at all.
///
/// Names are compared after `\` has been folded to `/`, which is what [`Archive`] does when it
/// collects them. Measured against the survey: of the 13 746 entry names in those 457 real
/// archives, this refuses **none**.
pub(crate) fn is_unsafe_entry_name(name: &str) -> bool {
    let b = name.as_bytes();
    name.contains("/../")
        || name.starts_with("../")
        || (name.len() >= 3 && name.ends_with("/.."))
        || name == ".."
        || name.starts_with('/')
        || (b.len() >= 2 && b[1] == b':' && b[0].is_ascii_alphabetic())
}

/// A zip container opened for reading, with [`Limits`] enforced.
///
/// Both readers take the same shape as upstream: collect every entry name once, then read the
/// handful of entries they recognise by index. This type owns that pair, so there is no way to
/// read an entry that skips the caps.
pub(crate) struct Archive<R: Read + Seek> {
    zip: zip::ZipArchive<R>,
    names: Vec<String>,
    limits: Limits,
    /// Uncompressed bytes still allowed across the whole archive.
    budget: u64,
}

impl Archive<std::fs::File> {
    /// Opens `path` under [`Limits::DEFAULT`]. A missing, empty, truncated or non-zip file is
    /// an `Io` error here — never a panic — which the CLI turns into a non-zero exit and a
    /// message.
    pub(crate) fn open(path: &Path) -> Result<Self, SlicingError> {
        let file = std::fs::File::open(path)
            .map_err(|e| SlicingError::Io(format!("Unable to open the file: {e}")))?;
        Self::new(file)
    }
}

impl<R: Read + Seek> Archive<R> {
    pub(crate) fn new(reader: R) -> Result<Self, SlicingError> {
        Self::with_limits(reader, Limits::DEFAULT)
    }

    pub(crate) fn with_limits(reader: R, limits: Limits) -> Result<Self, SlicingError> {
        let mut zip = zip::ZipArchive::new(reader)
            .map_err(|e| SlicingError::Io(format!("Unable to open the file: {e}")))?;

        // The entry count is known from the central directory alone, so it is checked before
        // anything is allocated per entry.
        if zip.len() > limits.entries {
            return Err(SlicingError::runtime(format!(
                "3MF archive has {} entries, more than the {} this reader accepts",
                zip.len(),
                limits.entries
            )));
        }

        let mut names = Vec::with_capacity(zip.len());
        let mut declared_total: u64 = 0;
        for i in 0..zip.len() {
            let entry = zip
                .by_index(i)
                .map_err(|e| SlicingError::Io(format!("Archive does not contain a valid model: {e}")))?;
            let declared = entry.size();
            if declared > limits.entry_bytes {
                return Err(SlicingError::runtime(format!(
                    "3MF entry {} declares {declared} uncompressed bytes, more than the {} this reader accepts",
                    entry.name(),
                    limits.entry_bytes
                )));
            }
            declared_total = declared_total.saturating_add(declared);
            if declared_total > limits.total_bytes {
                return Err(SlicingError::runtime(format!(
                    "3MF archive declares more than {} uncompressed bytes, more than this reader accepts",
                    limits.total_bytes
                )));
            }
            names.push(entry.name().replace('\\', "/"));
        }

        let budget = limits.total_bytes;
        Ok(Self {
            zip,
            names,
            limits,
            budget,
        })
    }

    /// Every entry name, backslashes folded to slashes, in central-directory order.
    pub(crate) fn names(&self) -> &[String] {
        &self.names
    }

    /// Reads one entry into memory, enforcing the per-entry and whole-archive caps on the
    /// bytes actually produced rather than on the bytes the archive claims.
    pub(crate) fn read(&mut self, index: usize) -> Result<Vec<u8>, SlicingError> {
        if let Some(name) = self.names.get(index) {
            if is_unsafe_entry_name(name) {
                return Err(SlicingError::runtime(format!(
                    "3MF entry {name} has an unsafe path and was not read"
                )));
            }
        }
        let allowed = self.budget.min(self.limits.entry_bytes);
        let mut entry = self
            .zip
            .by_index(index)
            .map_err(|e| SlicingError::Io(format!("Error while reading data to buffer: {e}")))?;
        let capacity = entry.size().min(PREALLOC_CLAMP) as usize;
        let mut buffer = Vec::with_capacity(capacity);
        // `take(allowed + 1)` so that an entry which produces more than it may is detected
        // rather than silently truncated, while never buffering more than one byte of the
        // overrun.
        let read = (&mut entry)
            .take(allowed.saturating_add(1))
            .read_to_end(&mut buffer)
            .map_err(|e| SlicingError::Io(format!("Error while reading data to buffer: {e}")))?
            as u64;
        if read > allowed {
            let name = self.names.get(index).cloned().unwrap_or_default();
            return Err(SlicingError::runtime(format!(
                "3MF entry {name} produces more than the {allowed} uncompressed bytes left in this reader's budget"
            )));
        }
        self.budget -= read;
        Ok(buffer)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use std::io::{Cursor, Write as _};

    use super::*;

    pub(crate) type Opts = zip::write::FileOptions<'static, ()>;

    pub(crate) fn stored() -> Opts {
        zip::write::FileOptions::default().compression_method(zip::CompressionMethod::Stored)
    }

    pub(crate) fn deflated() -> Opts {
        zip::write::FileOptions::default().compression_method(zip::CompressionMethod::Deflated)
    }

    /// Builds an archive in memory from `(entry name, contents)` pairs.
    pub(crate) fn zip_of(entries: &[(&str, &[u8])], opts: Opts) -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut zw = zip::ZipWriter::new(Cursor::new(&mut out));
            for (name, body) in entries {
                zw.start_file(*name, opts).unwrap();
                zw.write_all(body).unwrap();
            }
            zw.finish().unwrap();
        }
        out
    }

    /// Rewrites every uncompressed-size field in `bytes` — the one in each local file header
    /// (offset +22) and the one in each central-directory record (offset +24) — to `declared`.
    ///
    /// This is how a real bomb lies: the sizes a zip reports are metadata, not measurements,
    /// and nothing in the format makes them agree with the bytes the entry produces. Every
    /// archive this is used on is built from short ASCII with `Stored`, so a `PK` signature
    /// cannot occur inside the data.
    pub(crate) fn declare_size(mut bytes: Vec<u8>, declared: u32) -> Vec<u8> {
        let field = declared.to_le_bytes();
        for i in 0..bytes.len().saturating_sub(30) {
            let at = match &bytes[i..i + 4] {
                b"PK\x03\x04" => i + 22,
                b"PK\x01\x02" => i + 24,
                _ => continue,
            };
            bytes[at..at + 4].copy_from_slice(&field);
        }
        bytes
    }

    #[test]
    fn the_guard_catches_upstreams_four_shapes_and_the_two_local_ones() {
        for bad in [
            "3D/../../etc/passwd",
            "../3D/3dmodel.model",
            "3D/..",
            "..",
            "/3D/3dmodel.model",
            "C:/Windows/system32/drivers/etc/hosts",
        ] {
            assert!(is_unsafe_entry_name(bad), "{bad} should be refused");
        }
        for ok in [
            "3D/3dmodel.model",
            "3D/Objects/cube.stl_1.model",
            "Metadata/..model",
            "Metadata/a..b",
            "Metadata/plate_1.png;filename*=utf-8''plate_1.webp",
        ] {
            assert!(!is_unsafe_entry_name(ok), "{ok} should be accepted");
        }
    }

    // The limits are the product of a survey, so they are pinned: moving one is a decision to
    // be made against `docs/PROJECT_3MF.md`'s numbers, not a typo to be made in passing.
    // 909,246,197 bytes is the largest of the 457 archives surveyed, 452,947,794 its largest
    // single entry, and 214 the most entries in one. Compile-time assertions, so the build
    // fails rather than a test run.
    const _: () = assert!(MAX_TOTAL_BYTES > 909_246_197 * 2);
    const _: () = assert!(MAX_ENTRY_BYTES > 452_947_794 * 2);
    const _: () = assert!(MAX_ENTRIES > 214 * 10);
    // A per-entry cap above the whole archive's would make the latter unreachable.
    const _: () = assert!(MAX_ENTRY_BYTES <= MAX_TOTAL_BYTES);

    #[test]
    fn an_archive_with_too_many_entries_is_refused() {
        let names: Vec<String> = (0..MAX_ENTRIES + 1)
            .map(|i| format!("Metadata/e{i}.txt"))
            .collect();
        let entries: Vec<(&str, &[u8])> = names.iter().map(|n| (n.as_str(), b"x".as_slice())).collect();
        let e = Archive::new(Cursor::new(zip_of(&entries, stored())))
            .err()
            .unwrap();
        assert!(format!("{e}").contains("entries"), "{e}");

        // One fewer is fine, so the limit is the limit and not a general failure to open a
        // large archive.
        let ok = &entries[..MAX_ENTRIES];
        assert!(Archive::new(Cursor::new(zip_of(ok, stored()))).is_ok());
    }

    /// The declared-size half of the cap, which costs nothing: the archive is refused from its
    /// central directory, before an entry is inflated.
    #[test]
    fn an_entry_that_declares_more_than_the_per_entry_cap_is_refused() {
        // 1.5 GiB claimed by a 200-byte file: over the per-entry cap and under the whole
        // archive's, so only the per-entry check can catch it. (Removing that check and
        // leaving the total one in place must fail this test, and does.)
        let bytes = declare_size(
            zip_of(&[("3D/3dmodel.model", b"<model/>")], stored()),
            0x6000_0000,
        );
        assert!(
            bytes.len() < 1024,
            "the bomb itself is tiny: {} bytes",
            bytes.len()
        );
        let e = Archive::new(Cursor::new(bytes)).err().unwrap();
        let msg = format!("{e}");
        assert!(
            msg.contains("declares") && msg.contains("3D/3dmodel.model"),
            "{msg}"
        );

        // 0xFFFF_FFFE, i.e. ~4 GB, which is the shape that used to matter most: that number
        // reached `Vec::with_capacity` unexamined, so a 200-byte upload asked the allocator
        // for 4 GB and an allocation failure aborts the process instead of returning an
        // error. 0xFFFF_FFFF is avoided deliberately — it is the zip64 sentinel and means
        // "look in the extra field".
        let bytes = declare_size(
            zip_of(&[("3D/3dmodel.model", b"<model/>")], stored()),
            0xFFFF_FFFE,
        );
        assert!(Archive::new(Cursor::new(bytes)).is_err());
    }

    #[test]
    fn an_archive_that_declares_more_than_the_total_cap_is_refused() {
        // Three entries each declaring 1 GiB: none exceeds the per-entry cap, together they
        // exceed the archive's.
        let bytes = declare_size(
            zip_of(
                &[("a.model", b"<a/>"), ("b.model", b"<b/>"), ("c.model", b"<c/>")],
                stored(),
            ),
            1 << 30,
        );
        let e = Archive::new(Cursor::new(bytes)).err().unwrap();
        assert!(format!("{e}").contains("uncompressed bytes"), "{e}");
    }

    /// The half that matters, because the declared sizes are the attacker's to choose: the cap
    /// is enforced against the bytes the decompressor actually produces.
    ///
    /// Driven through [`Limits`] with small numbers so that the hostile archive stays a few
    /// kilobytes. A bomb that beats the real 2 GiB cap is the same file with more zeros —
    /// deflate's worst case is about 1032:1, and this one already runs at about 1000:1.
    #[test]
    fn an_entry_that_produces_more_than_its_budget_is_refused_while_reading() {
        let payload = vec![0u8; 1 << 20];
        let bytes = zip_of(&[("3D/3dmodel.model", payload.as_slice())], deflated());
        assert!(
            bytes.len() < 4096,
            "a megabyte of zeros deflates to {} bytes",
            bytes.len()
        );

        let small = Limits {
            entries: 16,
            entry_bytes: 64 << 10,
            total_bytes: 64 << 10,
        };
        // Its declared size is honest here, so it never reaches the read…
        let e = Archive::with_limits(Cursor::new(bytes.clone()), small)
            .err()
            .unwrap();
        assert!(format!("{e}").contains("declares"), "{e}");

        // …so lie about it, which is what a bomb does, and the read catches it instead.
        let lying = declare_size(bytes, 8);
        let mut archive = Archive::with_limits(Cursor::new(lying), small).unwrap();
        let e = archive.read(0).unwrap_err();
        assert!(format!("{e}").contains("produces more"), "{e}");
    }

    /// The whole-archive budget is spent across entries, so many small entries cannot add up
    /// to more than one large one is allowed.
    #[test]
    fn the_budget_is_shared_between_entries() {
        let payload = vec![b'x'; 400];
        let entries: Vec<(&str, &[u8])> = vec![
            ("a.txt", payload.as_slice()),
            ("b.txt", payload.as_slice()),
            ("c.txt", payload.as_slice()),
        ];
        let small = Limits {
            entries: 16,
            entry_bytes: 1 << 20,
            total_bytes: 1000,
        };
        // Each entry declares 300 bytes and produces 400, so the archive passes the up-front
        // check (900 of 1000) and the reads are what run out of budget.
        let bytes = declare_size(zip_of(&entries, deflated()), 300);
        let mut archive = Archive::with_limits(Cursor::new(bytes), small).unwrap();
        assert_eq!(archive.read(0).unwrap().len(), 400);
        assert_eq!(archive.read(1).unwrap().len(), 400);
        let e = archive.read(2).unwrap_err();
        assert!(format!("{e}").contains("produces more"), "{e}");
    }

    #[test]
    fn an_unsafe_entry_name_is_never_read() {
        let bytes = zip_of(
            &[
                ("3D/../../../../etc/passwd", b"root:x:0:0".as_slice()),
                ("3D/3dmodel.model", b"<model/>".as_slice()),
            ],
            stored(),
        );
        let mut archive = Archive::new(Cursor::new(bytes)).unwrap();
        let e = archive.read(0).unwrap_err();
        assert!(format!("{e}").contains("unsafe path"), "{e}");
        assert_eq!(archive.read(1).unwrap(), b"<model/>");
    }

    /// A `.3mf` that is not a zip, is empty, or stops in the middle is a clean error. Each of
    /// these is a plausible upload — a truncated transfer, a renamed STL, an empty file from a
    /// failed save — and none of them may panic, because the process is the product's
    /// slicer and a panic is a 500 with no message.
    #[test]
    fn a_file_that_is_not_a_zip_is_an_error_and_not_a_panic() {
        assert!(Archive::new(Cursor::new(Vec::new())).is_err());
        assert!(Archive::new(Cursor::new(b"solid cube\nfacet normal 0 0 1\n".to_vec())).is_err());

        let whole = zip_of(&[("3D/3dmodel.model", b"<model/>")], deflated());
        for keep in [1, whole.len() / 3, whole.len() / 2, whole.len() - 1] {
            assert!(
                Archive::new(Cursor::new(whole[..keep].to_vec())).is_err(),
                "a {keep}-byte prefix of a {}-byte archive loaded",
                whole.len()
            );
        }

        // A zip whose central directory is intact but whose data is corrupt opens, and fails
        // on the read.
        let mut corrupt = whole.clone();
        let at = corrupt.len() / 2;
        corrupt[at] ^= 0xFF;
        if let Ok(mut archive) = Archive::new(Cursor::new(corrupt)) {
            let _ = archive.read(0);
        }
    }
}

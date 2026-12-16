//! Port of deps_src/admesh/stl_io.cpp (OrcaSlicer v2.3.2): `stl_stats_out`,
//! `stl_write_ascii`, `stl_write_binary`, `stl_print_neighbors`, the `stl_write_vertex` /
//! `stl_write_facet` / `stl_write_neighbor` debug printers, `stl_write_quad_object` and
//! `stl_write_dxf`.
//!
//! Every writer comes in two flavours: `xxx(path, ..)` opens the file like upstream, and
//! `xxx_to(&mut impl Write, ..)` writes to any sink (used by the round-trip tests). The
//! `printf` formats are reproduced by the `format_c_*` helpers; the binary writer is
//! little-endian on every host (`stl_internal_reverse_quads` is not ported).

use std::io::{self, BufWriter, Write};
use std::path::Path;

use crate::stl::*;
use crate::AdmeshError;

/// `printf("% .8E", v)`: space flag, 8 decimals, uppercase exponent with sign and at least
/// two digits (`INF` / `NAN` for non-finite values).
pub fn format_c_e8_space(v: f32) -> String {
    let sign = if v.is_sign_negative() { "-" } else { " " };
    if v.is_nan() {
        return format!("{sign}NAN");
    }
    if v.is_infinite() {
        return format!("{sign}INF");
    }
    let s = format!("{:.8E}", v.abs());
    let (mant, exp) = s.split_once('E').unwrap_or((&s, "0"));
    let e: i32 = exp.parse().unwrap_or(0);
    let esign = if e < 0 { '-' } else { '+' };
    format!("{sign}{mant}E{esign}{:02}", e.abs())
}

/// `printf("% f", v)`: `format_c_f` with the space flag.
pub fn format_c_f_space(v: f64) -> String {
    let s = format_c_f(v);
    if s.starts_with('-') {
        s
    } else {
        format!(" {s}")
    }
}

/// `printf("%1.1f", v)`.
fn format_c_f1(v: f64) -> String {
    format!("{v:.1}")
}

impl StlFile {
    /// `stl_stats_out(stl, file, input_file)`.
    pub fn stats_out(&self, w: &mut impl Write, input_file: &str) -> io::Result<()> {
        let s = &self.stats;
        writeln!(w)?;
        writeln!(
            w,
            "================= Results produced by ADMesh version unknown ================"
        )?;
        writeln!(w, "Input file         : {input_file}")?;
        if s.type_ == StlType::Binary {
            writeln!(w, "File type          : Binary STL file")?;
        } else {
            writeln!(w, "File type          : ASCII STL file")?;
        }
        writeln!(w, "Header             : {}", s.header_str())?;
        writeln!(w, "============== Size ==============")?;
        writeln!(
            w,
            "Min X = {}, Max X = {}",
            format_c_f_space(s.min.x as f64),
            format_c_f_space(s.max.x as f64)
        )?;
        writeln!(
            w,
            "Min Y = {}, Max Y = {}",
            format_c_f_space(s.min.y as f64),
            format_c_f_space(s.max.y as f64)
        )?;
        writeln!(
            w,
            "Min Z = {}, Max Z = {}",
            format_c_f_space(s.min.z as f64),
            format_c_f_space(s.max.z as f64)
        )?;
        writeln!(
            w,
            "========= Facet Status ========== Original ============ Final ===="
        )?;
        writeln!(
            w,
            "Number of facets                 : {:>5}               {:>5}",
            s.original_num_facets, s.number_of_facets
        )?;
        writeln!(
            w,
            "Facets with 1 disconnected edge  : {:>5}               {:>5}",
            s.facets_w_1_bad_edge,
            s.connected_facets_2_edge - s.connected_facets_3_edge
        )?;
        writeln!(
            w,
            "Facets with 2 disconnected edges : {:>5}               {:>5}",
            s.facets_w_2_bad_edge,
            s.connected_facets_1_edge - s.connected_facets_2_edge
        )?;
        writeln!(
            w,
            "Facets with 3 disconnected edges : {:>5}               {:>5}",
            s.facets_w_3_bad_edge,
            s.number_of_facets as i32 - s.connected_facets_1_edge
        )?;
        writeln!(
            w,
            "Total disconnected facets        : {:>5}               {:>5}",
            s.facets_w_1_bad_edge + s.facets_w_2_bad_edge + s.facets_w_3_bad_edge,
            s.number_of_facets as i32 - s.connected_facets_3_edge
        )?;
        writeln!(
            w,
            "=== Processing Statistics ===     ===== Other Statistics ====="
        )?;
        writeln!(
            w,
            "Number of parts       : {:>5}        Volume   : {}",
            s.number_of_parts,
            format_c_f(s.volume as f64)
        )?;
        writeln!(w, "Degenerate facets     : {:>5}", s.degenerate_facets)?;
        writeln!(w, "Edges fixed           : {:>5}", s.edges_fixed)?;
        writeln!(w, "Facets removed        : {:>5}", s.facets_removed)?;
        writeln!(w, "Facets added          : {:>5}", s.facets_added)?;
        writeln!(w, "Facets reversed       : {:>5}", s.facets_reversed)?;
        writeln!(w, "Backwards edges       : {:>5}", s.backwards_edges)?;
        writeln!(w, "Normals fixed         : {:>5}", s.normals_fixed)?;
        Ok(())
    }

    /// `stl_write_ascii(stl, file, label)`.
    pub fn write_ascii(&self, path: impl AsRef<Path>, label: &str) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.write_ascii_to(&mut w, label)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `stl_write_ascii`.
    pub fn write_ascii_to(&self, w: &mut impl Write, label: &str) -> io::Result<()> {
        writeln!(w, "solid  {label}")?;
        for i in 0..self.stats.number_of_facets as usize {
            let f = &self.facet_start[i];
            let e = |v: Vertex| {
                format!(
                    "{} {} {}",
                    format_c_e8_space(v.x),
                    format_c_e8_space(v.y),
                    format_c_e8_space(v.z)
                )
            };
            writeln!(w, "  facet normal {}", e(f.normal))?;
            writeln!(w, "    outer loop")?;
            writeln!(w, "      vertex {}", e(f.vertex[0]))?;
            writeln!(w, "      vertex {}", e(f.vertex[1]))?;
            writeln!(w, "      vertex {}", e(f.vertex[2]))?;
            writeln!(w, "    endloop")?;
            writeln!(w, "  endfacet")?;
        }
        writeln!(w, "endsolid  {label}")?;
        Ok(())
    }

    /// `stl_write_binary(stl, file, label)`.
    pub fn write_binary(&self, path: impl AsRef<Path>, label: &str) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.write_binary_to(&mut w, label)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `stl_write_binary`: the label (truncated / zero padded to 80 bytes), the facet
    /// count as little-endian `u32`, then every facet of `facet_start` as a 50-byte record.
    pub fn write_binary_to(&self, w: &mut impl Write, label: &str) -> io::Result<()> {
        let mut header = [0u8; LABEL_SIZE];
        let lb = label.as_bytes();
        let n = lb.len().min(LABEL_SIZE);
        header[..n].copy_from_slice(&lb[..n]);
        w.write_all(&header)?;
        w.write_all(&self.stats.number_of_facets.to_le_bytes())?;
        for facet in &self.facet_start {
            w.write_all(&facet.to_le_bytes())?;
        }
        Ok(())
    }

    /// `stl_print_neighbors(stl, file)`.
    pub fn print_neighbors(&self, path: impl AsRef<Path>) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.print_neighbors_to(&mut w)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `stl_print_neighbors`.
    pub fn print_neighbors_to(&self, w: &mut impl Write) -> io::Result<()> {
        for i in 0..self.stats.number_of_facets as usize {
            let n = &self.neighbors_start[i];
            writeln!(
                w,
                "{}, {},{}, {},{}, {},{}",
                i,
                n.neighbor[0],
                n.which_vertex_not[0],
                n.neighbor[1],
                n.which_vertex_not[1],
                n.neighbor[2],
                n.which_vertex_not[2]
            )?;
        }
        Ok(())
    }

    /// `stl_write_vertex(stl, facet, vertex)`: the line it prints, without the trailing newline.
    pub fn format_vertex(&self, facet: usize, vertex: usize) -> String {
        let v = self.facet_start[facet].vertex[vertex];
        format!(
            "  vertex {}/{} {} {} {}",
            vertex,
            facet,
            format_c_e8_space(v.x),
            format_c_e8_space(v.y),
            format_c_e8_space(v.z)
        )
    }

    /// `stl_write_facet(stl, label, facet)`: the four lines it prints.
    pub fn format_facet(&self, label: &str, facet: usize) -> String {
        format!(
            "facet ({})/ {}\n{}\n{}\n{}\n",
            facet,
            label,
            self.format_vertex(facet, 0),
            self.format_vertex(facet, 1),
            self.format_vertex(facet, 2)
        )
    }

    /// `stl_write_neighbor(stl, facet)`: the line it prints, without the trailing newline.
    pub fn format_neighbor(&self, facet: usize) -> String {
        let n = &self.neighbors_start[facet];
        format!(
            "Neighbors {}: {}, {}, {} ;  {}, {}, {}",
            facet,
            n.neighbor[0],
            n.neighbor[1],
            n.neighbor[2],
            n.which_vertex_not[0],
            n.which_vertex_not[1],
            n.which_vertex_not[2]
        )
    }

    /// `stl_write_quad_object(stl, file)`.
    pub fn write_quad_object(&self, path: impl AsRef<Path>) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.write_quad_object_to(&mut w)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `stl_write_quad_object` (all four colours are zero upstream).
    pub fn write_quad_object_to(&self, w: &mut impl Write) -> io::Result<()> {
        let connect_color = Vertex::zero();
        let uncon_1_color = Vertex::zero();
        let uncon_2_color = Vertex::zero();
        let uncon_3_color = Vertex::zero();
        writeln!(w, "CQUAD")?;
        for i in 0..self.stats.number_of_facets as usize {
            let color = match self.neighbors_start[i].num_neighbors() {
                1 => uncon_2_color,
                2 => uncon_1_color,
                3 => connect_color,
                _ => uncon_3_color,
            };
            let f = &self.facet_start[i];
            for &k in &[0usize, 1, 2, 2] {
                let v = f.vertex[k];
                writeln!(
                    w,
                    "{} {} {}    {} {} {} 1",
                    format_c_f(v.x as f64),
                    format_c_f(v.y as f64),
                    format_c_f(v.z as f64),
                    format_c_f1(color.x as f64),
                    format_c_f1(color.y as f64),
                    format_c_f1(color.z as f64)
                )?;
            }
        }
        Ok(())
    }

    /// `stl_write_dxf(stl, file, label)`.
    pub fn write_dxf(&self, path: impl AsRef<Path>, label: &str) -> Result<(), AdmeshError> {
        let mut w = BufWriter::new(std::fs::File::create(path)?);
        self.write_dxf_to(&mut w, label)?;
        w.flush()?;
        Ok(())
    }

    /// Body of `stl_write_dxf`.
    pub fn write_dxf_to(&self, w: &mut impl Write, label: &str) -> io::Result<()> {
        write!(w, "999\n{label}\n")?;
        write!(w, "0\nSECTION\n2\nHEADER\n0\nENDSEC\n")?;
        write!(
            w,
            "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n1\n\t0\nLAYER\n2\n0\n70\n0\n62\n7\n6\nCONTINUOUS\n0\nENDTAB\n0\nENDSEC\n"
        )?;
        write!(w, "0\nSECTION\n2\nBLOCKS\n0\nENDSEC\n")?;
        write!(w, "0\nSECTION\n2\nENTITIES\n")?;
        for i in 0..self.stats.number_of_facets as usize {
            let f = &self.facet_start[i];
            write!(w, "0\n3DFACE\n8\n0\n")?;
            for (k, code) in [(0usize, 0), (1, 1), (2, 2), (2, 3)] {
                let v = f.vertex[k];
                write!(
                    w,
                    "1{}\n{}\n2{}\n{}\n3{}\n{}\n",
                    code,
                    format_c_f(v.x as f64),
                    code,
                    format_c_f(v.y as f64),
                    code,
                    format_c_f(v.z as f64)
                )?;
            }
        }
        write!(w, "0\nENDSEC\n0\nEOF\n")?;
        Ok(())
    }
}

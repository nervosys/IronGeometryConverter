use super::*;
use crate::registry::ImportContext;
use iron_codec::deflate::{Level, zlib_compress};
use iron_codec::inflate::crc32;

fn read_legacy(bytes: &[u8]) -> Result<Document<f64>> {
    VtkImporter::legacy().read(bytes, &ImportContext::default())
}

fn read_xml(bytes: &[u8]) -> Result<Document<f64>> {
    VtkImporter::poly_data().read(bytes, &ImportContext::default())
}

fn mesh(doc: &Document<f64>) -> &Mesh<f64> {
    &doc.meshes[0]
}

const HEADER: &str = "# vtk DataFile Version 3.0\ntest\nASCII\n";

#[test]
fn polydata_polygons_with_point_and_cell_data() {
    let text = format!(
        "{HEADER}DATASET POLYDATA\nPOINTS 5 float\n0 0 0  1 0 0  1 1 0  0 1 0  2 0 0\n\
         POLYGONS 2 9\n4 0 1 2 3\n3 1 4 2\n\
         POINT_DATA 5\nSCALARS temp float 1\nLOOKUP_TABLE default\n1 2 3 4 5\n\
         NORMALS n float\n0 0 1 0 0 1 0 0 1 0 0 1 0 0 1\n\
         TEXTURE_COORDINATES uv 2 float\n0 0 1 0 1 1 0 1 2 0\n\
         CELL_DATA 2\nSCALARS id int\nLOOKUP_TABLE default\n10 20\n"
    );
    let doc = read_legacy(text.as_bytes()).unwrap();
    let m = mesh(&doc);
    assert_eq!(m.positions.len(), 5);
    assert_eq!(m.indices.len(), 9); // quad -> 2 triangles, plus 1
    let temp = m.attributes.get("temp").unwrap();
    assert_eq!(temp.data.len(), 5);
    assert!(m.attributes.vec3(names::NORMAL).is_some());
    assert!(m.attributes.vec2(names::UV).is_some());
    let id = m.attributes.get("id").unwrap();
    assert_eq!(id.domain, Domain::Face);
    assert_eq!(id.data, AttributeData::Int(vec![10, 10, 20]));
}

#[test]
fn new_style_offsets_layout() {
    let text = format!(
        "{HEADER}DATASET POLYDATA\nPOINTS 3 float\n0 0 0 1 0 0 0 1 0\n\
         POLYGONS 2 3\nOFFSETS vtktypeint64\n0 3\nCONNECTIVITY vtktypeint64\n0 1 2\n"
    );
    let doc = read_legacy(text.as_bytes()).unwrap();
    assert_eq!(mesh(&doc).indices, vec![0, 1, 2]);
}

fn hex_points() -> &'static str {
    "0 0 0  1 0 0  1 1 0  0 1 0  0 0 1  1 0 1  1 1 1  0 1 1"
}

#[test]
fn a_hexahedron_gives_twelve_triangles() {
    let text = format!(
        "{HEADER}DATASET UNSTRUCTURED_GRID\nPOINTS 8 float\n{}\nCELLS 1 9\n8 0 1 2 3 4 5 6 7\nCELL_TYPES 1\n12\n\
         CELL_DATA 1\nSCALARS c float\nLOOKUP_TABLE default\n7\n",
        hex_points()
    );
    let doc = read_legacy(text.as_bytes()).unwrap();
    let m = mesh(&doc);
    assert_eq!(m.indices.len() / 3, 12);
    assert_eq!(
        m.attributes.get("c").unwrap().data,
        AttributeData::Scalar(vec![7.0; 12])
    );
}

#[test]
fn two_tetrahedra_sharing_a_face_leave_six_boundary_triangles() {
    let text = format!(
        "{HEADER}DATASET UNSTRUCTURED_GRID\nPOINTS 5 float\n0 0 0 1 0 0 0 1 0 0 0 1 1 1 1\n\
         CELLS 2 10\n4 0 1 2 3\n4 1 2 3 4\nCELL_TYPES 2\n10\n10\n"
    );
    let doc = read_legacy(text.as_bytes()).unwrap();
    assert_eq!(mesh(&doc).indices.len() / 3, 6);
}

#[test]
fn wedge_pyramid_voxel_and_pixel_cells() {
    let text = format!(
        "{HEADER}DATASET UNSTRUCTURED_GRID\nPOINTS 8 float\n{}\n\
         CELLS 4 {}\n8 0 1 3 2 4 5 7 6\n6 0 1 2 4 5 6\n5 0 1 2 3 4\n4 0 1 3 2\nCELL_TYPES 4\n11\n13\n14\n8\n",
        hex_points(),
        9 + 7 + 6 + 5
    );
    let doc = read_legacy(text.as_bytes()).unwrap();
    // voxel 12, wedge 8, pyramid 6, pixel 2; none of the faces are shared
    // between the solids except by index coincidence, which only removes pairs.
    assert!(mesh(&doc).indices.len() / 3 > 0);
}

#[test]
fn points_only_becomes_a_cloud() {
    let text = format!(
        "{HEADER}DATASET POLYDATA\nPOINTS 3 float\n0 0 0 1 0 0 0 1 0\nVERTICES 1 4\n3 0 1 2\n\
         POINT_DATA 3\nCOLOR_SCALARS c 3\n1 0 0 0 1 0 0 0 1\n"
    );
    let doc = read_legacy(text.as_bytes()).unwrap();
    assert!(doc.meshes.is_empty());
    assert_eq!(doc.clouds[0].positions.len(), 3);
    assert!(doc.clouds[0].attributes.get(names::COLOR).is_some());
}

#[test]
fn lines_are_dropped_with_a_note() {
    let text = format!(
        "{HEADER}DATASET POLYDATA\nPOINTS 3 float\n0 0 0 1 0 0 0 1 0\nLINES 1 4\n3 0 1 2\n\
         POLYGONS 1 4\n3 0 1 2\n"
    );
    let doc = read_legacy(text.as_bytes()).unwrap();
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("line/polyline"))
    );
}

#[test]
fn structured_datasets_are_refused() {
    let text = format!("{HEADER}DATASET STRUCTURED_POINTS\nDIMENSIONS 2 2 2\n");
    let e = read_legacy(text.as_bytes()).unwrap_err().to_string();
    assert!(e.contains("STRUCTURED_POINTS"), "{e}");
}

fn binary_legacy() -> Vec<u8> {
    let mut v =
        b"# vtk DataFile Version 3.0\nbin\nBINARY\nDATASET POLYDATA\nPOINTS 4 float\n".to_vec();
    for p in [0.0f32, 0., 0., 1., 0., 0., 1., 1., 0., 0., 1., 0.] {
        v.extend_from_slice(&p.to_be_bytes());
    }
    v.extend_from_slice(b"\nPOLYGONS 1 5\n");
    for i in [4i32, 0, 1, 2, 3] {
        v.extend_from_slice(&i.to_be_bytes());
    }
    v.extend_from_slice(b"\nPOINT_DATA 4\nSCALARS s double 1\nLOOKUP_TABLE default\n");
    for s in [1.5f64, 2.5, 3.5, 4.5] {
        v.extend_from_slice(&s.to_be_bytes());
    }
    v.push(b'\n');
    v
}

#[test]
fn binary_big_endian_legacy() {
    let doc = read_legacy(&binary_legacy()).unwrap();
    let m = mesh(&doc);
    assert_eq!(m.positions[2], Vec3::new(1.0, 1.0, 0.0));
    assert_eq!(m.indices.len(), 6);
    assert_eq!(
        m.attributes.get("s").unwrap().data,
        AttributeData::Scalar(vec![1.5, 2.5, 3.5, 4.5])
    );
}

// --- XML ---

#[derive(Clone, Copy)]
enum Packer {
    Lz4,
    Lzma,
}

/// An LZ4 block holding `data` as one run of literals.
fn lz4_literals(data: &[u8]) -> Vec<u8> {
    let mut out = vec![(data.len().min(15) as u8) << 4];
    if data.len() >= 15 {
        let mut rest = data.len() - 15;
        while rest >= 255 {
            out.push(255);
            rest -= 255;
        }
        out.push(rest as u8);
    }
    out.extend_from_slice(data);
    out
}

fn xz_vli(mut n: usize) -> Vec<u8> {
    let mut out = Vec::new();
    while n >= 0x80 {
        out.push((n & 0x7F) as u8 | 0x80);
        n >>= 7;
    }
    out.push(n as u8);
    out
}

/// A `.xz` stream (CRC-32 check) whose one block stores `data` in an
/// uncompressed LZMA2 chunk.
fn xz_stored(data: &[u8]) -> Vec<u8> {
    let flags = [0u8, 1];
    let mut out = b"\xFD7zXZ\0".to_vec();
    out.extend(flags);
    out.extend(crc32(&flags).to_le_bytes());
    let mut head = vec![2u8, 0, 0x21, 1, 0, 0, 0, 0];
    head.extend(crc32(&head).to_le_bytes());
    out.extend(&head);
    let mut chunk = vec![1u8];
    chunk.extend(((data.len() - 1) as u16).to_be_bytes());
    chunk.extend(data);
    chunk.push(0);
    out.extend(&chunk);
    let used = head.len() + chunk.len();
    out.extend(vec![0u8; (4 - used % 4) % 4]);
    out.extend(crc32(data).to_le_bytes());
    let mut index = vec![0u8, 1];
    index.extend(xz_vli(used + 4));
    index.extend(xz_vli(data.len()));
    while !index.len().is_multiple_of(4) {
        index.push(0);
    }
    index.extend(crc32(&index).to_le_bytes());
    out.extend(&index);
    let mut footer = (((index.len() / 4) - 1) as u32).to_le_bytes().to_vec();
    footer.extend(flags);
    out.extend(crc32(&footer).to_le_bytes());
    out.extend(footer);
    out.extend(b"YZ");
    out
}

#[derive(Clone, Copy)]
enum Mode {
    Ascii,
    /// Base64 binary with 16-byte blocks packed by LZ4 or LZMA.
    Packed(Packer),
    Binary {
        compress: bool,
        wide: bool,
    },
    AppendedRaw,
    AppendedB64,
}

fn b64(bytes: &[u8]) -> String {
    const A: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = String::new();
    for c in bytes.chunks(3) {
        let n = (u32::from(c[0]) << 16)
            | (u32::from(*c.get(1).unwrap_or(&0)) << 8)
            | u32::from(*c.get(2).unwrap_or(&0));
        for k in 0..4 {
            if k <= c.len() {
                s.push(A[((n >> (18 - 6 * k)) & 63) as usize] as char);
            } else {
                s.push('=');
            }
        }
    }
    s
}

fn word(v: usize, wide: bool) -> Vec<u8> {
    if wide {
        (v as u64).to_le_bytes().to_vec()
    } else {
        (v as u32).to_le_bytes().to_vec()
    }
}

/// The wire form of one array (header and payload), already as bytes.
fn payload(data: &[u8], compress: bool, wide: bool) -> (Vec<u8>, Vec<u8>) {
    if !compress {
        return (word(data.len(), wide), data.to_vec());
    }
    packed_payload(data, wide, &|c| zlib_compress(c, Level::DEFAULT))
}

/// Like [`payload`], compressing 16-byte blocks with `pack`, so anything
/// longer exercises several blocks and a partial last one.
fn packed_payload(data: &[u8], wide: bool, pack: &dyn Fn(&[u8]) -> Vec<u8>) -> (Vec<u8>, Vec<u8>) {
    let chunks: Vec<Vec<u8>> = data.chunks(16).map(pack).collect();
    let last = data.len() % 16;
    let mut header = word(chunks.len(), wide);
    header.extend(word(16, wide));
    header.extend(word(last, wide));
    for c in &chunks {
        header.extend(word(c.len(), wide));
    }
    (header, chunks.concat())
}

struct Writer {
    mode: Mode,
    appended: Vec<u8>,
}

impl Writer {
    fn array(&mut self, ty: &str, name: &str, comps: usize, values: &[f64]) -> String {
        let bytes: Vec<u8> = match ty {
            "Float32" => values
                .iter()
                .flat_map(|v| (*v as f32).to_le_bytes())
                .collect(),
            "Int32" => values
                .iter()
                .flat_map(|v| (*v as i32).to_le_bytes())
                .collect(),
            "UInt8" => values.iter().map(|v| *v as u8).collect(),
            _ => unreachable!(),
        };
        let open =
            format!("<DataArray type=\"{ty}\" Name=\"{name}\" NumberOfComponents=\"{comps}\"");
        match self.mode {
            Mode::Ascii => {
                let text: Vec<String> = values.iter().map(|v| v.to_string()).collect();
                format!("{open} format=\"ascii\">{}</DataArray>", text.join(" "))
            }
            Mode::Binary { compress, wide } => {
                let (h, p) = payload(&bytes, compress, wide);
                format!(
                    "{open} format=\"binary\">{}{}</DataArray>",
                    if compress {
                        b64(&h) + &b64(&p)
                    } else {
                        b64(&[h, p].concat())
                    },
                    ""
                )
            }
            Mode::Packed(packer) => {
                let (h, p) = match packer {
                    Packer::Lz4 => packed_payload(&bytes, false, &lz4_literals),
                    Packer::Lzma => packed_payload(&bytes, false, &xz_stored),
                };
                format!(
                    "{open} format=\"binary\">{}{}</DataArray>",
                    b64(&h),
                    b64(&p)
                )
            }
            Mode::AppendedRaw | Mode::AppendedB64 => {
                let (h, p) = payload(&bytes, false, false);
                let offset = self.appended.len();
                if matches!(self.mode, Mode::AppendedRaw) {
                    self.appended.extend(h);
                    self.appended.extend(p);
                } else {
                    self.appended.extend(b64(&[h, p].concat()).bytes());
                }
                format!("{open} format=\"appended\" offset=\"{offset}\"/>")
            }
        }
    }
}

/// A quad and a triangle with a point scalar and a cell scalar.
fn vtp(mode: Mode) -> Vec<u8> {
    let mut w = Writer {
        mode,
        appended: Vec::new(),
    };
    let points = w.array(
        "Float32",
        "Points",
        3,
        &[0., 0., 0., 1., 0., 0., 1., 1., 0., 0., 1., 0., 2., 0., 0.],
    );
    let conn = w.array("Int32", "connectivity", 1, &[0., 1., 2., 3., 1., 4., 2.]);
    let offs = w.array("Int32", "offsets", 1, &[4., 7.]);
    let temp = w.array("Float32", "temp", 1, &[1., 2., 3., 4., 5.]);
    let id = w.array("Int32", "id", 1, &[10., 20.]);
    let header = match mode {
        Mode::Binary {
            compress,
            wide: true,
        } => format!(
            " header_type=\"UInt64\"{}",
            if compress {
                " compressor=\"vtkZLibDataCompressor\""
            } else {
                ""
            }
        ),
        Mode::Binary { compress: true, .. } => " compressor=\"vtkZLibDataCompressor\"".into(),
        Mode::Packed(Packer::Lz4) => " compressor=\"vtkLZ4DataCompressor\"".into(),
        Mode::Packed(Packer::Lzma) => " compressor=\"vtkLZMADataCompressor\"".into(),
        _ => String::new(),
    };
    let mut xml = format!(
        "<?xml version=\"1.0\"?>\n<VTKFile type=\"PolyData\" version=\"1.0\" byte_order=\"LittleEndian\"{header}>\n\
         <PolyData><Piece NumberOfPoints=\"5\" NumberOfVerts=\"0\" NumberOfLines=\"0\" NumberOfStrips=\"0\" NumberOfPolys=\"2\">\n\
         <PointData>{temp}</PointData><CellData>{id}</CellData><Points>{points}</Points>\n\
         <Polys>{conn}{offs}</Polys></Piece></PolyData>\n"
    )
    .into_bytes();
    match mode {
        Mode::AppendedRaw | Mode::AppendedB64 => {
            let enc = if matches!(mode, Mode::AppendedRaw) {
                "raw"
            } else {
                "base64"
            };
            xml.extend(format!("<AppendedData encoding=\"{enc}\">\n_").bytes());
            xml.extend(&w.appended);
            xml.extend(b"\n</AppendedData>\n</VTKFile>\n");
        }
        _ => xml.extend(b"</VTKFile>\n"),
    }
    xml
}

#[test]
fn every_vtp_encoding_gives_the_same_mesh() {
    let modes = [
        Mode::Ascii,
        Mode::Binary {
            compress: false,
            wide: false,
        },
        Mode::Binary {
            compress: false,
            wide: true,
        },
        Mode::Binary {
            compress: true,
            wide: false,
        },
        Mode::Binary {
            compress: true,
            wide: true,
        },
        Mode::AppendedRaw,
        Mode::AppendedB64,
        Mode::Packed(Packer::Lz4),
        Mode::Packed(Packer::Lzma),
    ];
    let reference = read_xml(&vtp(Mode::Ascii)).unwrap();
    let r = mesh(&reference);
    assert_eq!(r.indices.len(), 9);
    assert!(r.attributes.get("temp").is_some());
    assert_eq!(
        r.attributes.get("id").unwrap().data,
        AttributeData::Int(vec![10, 10, 20])
    );
    for mode in modes {
        let doc = read_xml(&vtp(mode)).unwrap();
        assert_eq!(mesh(&doc).positions, r.positions);
        assert_eq!(mesh(&doc).indices, r.indices);
        assert_eq!(mesh(&doc).attributes, r.attributes);
    }
}

#[test]
fn unsupported_compressors_and_types_are_refused() {
    let xml = String::from_utf8(vtp(Mode::Ascii)).unwrap().replace(
        "byte_order",
        "compressor=\"vtkBrotliDataCompressor\" byte_order",
    );
    assert!(
        read_xml(xml.as_bytes())
            .unwrap_err()
            .to_string()
            .contains("compressor")
    );
    let xml = String::from_utf8(vtp(Mode::Ascii))
        .unwrap()
        .replace("PolyData\"", "ImageData\"");
    assert!(read_xml(xml.as_bytes()).is_err());
}

#[test]
fn vtu_hexahedron_and_multiple_pieces() {
    let piece = |shift: f64| {
        let pts: Vec<String> = [
            [0., 0., 0.],
            [1., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [1., 0., 1.],
            [1., 1., 1.],
            [0., 1., 1.],
        ]
        .iter()
        .map(|p| format!("{} {} {}", p[0] + shift, p[1], p[2]))
        .collect();
        format!(
            "<Piece NumberOfPoints=\"8\" NumberOfCells=\"1\"><Points><DataArray type=\"Float32\" NumberOfComponents=\"3\" format=\"ascii\">{}</DataArray></Points>\
             <Cells><DataArray type=\"Int32\" Name=\"connectivity\" format=\"ascii\">0 1 2 3 4 5 6 7</DataArray>\
             <DataArray type=\"Int32\" Name=\"offsets\" format=\"ascii\">8</DataArray>\
             <DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">12</DataArray></Cells></Piece>",
            pts.join(" ")
        )
    };
    let xml = format!(
        "<VTKFile type=\"UnstructuredGrid\"><UnstructuredGrid>{}{}</UnstructuredGrid></VTKFile>",
        piece(0.0),
        piece(5.0)
    );
    let doc = VtkImporter::unstructured()
        .read(xml.as_bytes(), &ImportContext::default())
        .unwrap();
    assert_eq!(mesh(&doc).positions.len(), 16);
    assert_eq!(mesh(&doc).indices.len() / 3, 24);
}

#[test]
fn damaged_input_never_panics() {
    let mut inputs: Vec<(bool, Vec<u8>)> = vec![
        (true, binary_legacy()),
        (
            true,
            format!(
                "{HEADER}DATASET UNSTRUCTURED_GRID\nPOINTS 8 float\n{}\nCELLS 1 9\n8 0 1 2 3 4 5 6 7\nCELL_TYPES 1\n12\n\
                 POINT_DATA 8\nSCALARS s float 1\nLOOKUP_TABLE default\n1 2 3 4 5 6 7 8\n",
                hex_points()
            )
            .into_bytes(),
        ),
    ];
    for mode in [
        Mode::Ascii,
        Mode::Binary {
            compress: true,
            wide: false,
        },
        Mode::AppendedRaw,
        Mode::AppendedB64,
    ] {
        inputs.push((false, vtp(mode)));
    }
    for (legacy, bytes) in inputs {
        let read = |b: &[u8]| {
            let _ = if legacy { read_legacy(b) } else { read_xml(b) };
        };
        for cut in 0..bytes.len() {
            read(&bytes[..cut]);
        }
        for i in 0..bytes.len() {
            for flip in [0xFFu8, 0x80, 0x01] {
                let mut copy = bytes.clone();
                copy[i] ^= flip;
                read(&copy);
            }
        }
    }
}

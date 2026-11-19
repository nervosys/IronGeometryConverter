//! `iron_cad::freecad::read` and `iron_cad::brep::read` (the ports of
//! cadmpeg's FreeCAD reader) against cadmpeg's own FCStd codec. The ports
//! replace cadmpeg for FreeCAD once they read what cadmpeg reads; this test
//! reports triangles, area, volume and bounds for both and asserts the port
//! covers what cadmpeg covers. It goes when cadmpeg does.
//!
//! No FCStd file is kept in this repository, so the archives are built here:
//! each F3D reference shape file (`cheese.brep`, `f3d.brep`, `f3d.bin.brep`)
//! is wrapped as the `Shape` of one object, and a few hand-built documents
//! test placement, visibility and colour on `f3d.brep`. The reference data
//! lives in the igv repository (`IGV_F3D_DATA`, or beside this checkout);
//! every test skips (loudly) when it is absent. The same bytes go to both
//! readers.

#![cfg(feature = "native-cad")]

use iron_codec::zip::{METHOD_STORED, ZipWriter};
use iron_formats::{ImportContext, Importer};
use iron_geom::{Document, TessellationOptions};
use std::path::PathBuf;

fn data(name: &str) -> Option<Vec<u8>> {
    let dir = std::env::var_os("IGV_F3D_DATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
                "../../../../modeling/visualization/IronGeometryVisualizer/reference/f3d/testing/data",
            )
        });
    match std::fs::read(dir.join(name)) {
        Ok(b) => Some(b),
        Err(_) => {
            eprintln!("skipped: {name} not found in {}", dir.display());
            None
        }
    }
}

/// What a document comes to once meshed.
#[derive(Debug, Clone, Copy)]
struct Measure {
    triangles: usize,
    area: f64,
    volume: f64,
    lo: [f64; 3],
    hi: [f64; 3],
    materials: usize,
    skipped: usize,
    faces: usize,
}

fn measure(doc: &Document<f64>) -> Measure {
    let mut m = Measure {
        triangles: 0,
        area: 0.0,
        volume: 0.0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        materials: doc.materials.len(),
        skipped: 0,
        faces: 0,
    };
    let mut take = |mesh: &iron_geom::Mesh<f64>| {
        m.triangles += mesh.num_faces();
        m.area += mesh.surface_area();
        m.volume += mesh.signed_volume();
        for p in &mesh.positions {
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(v);
                m.hi[k] = m.hi[k].max(v);
            }
        }
    };
    for mesh in &doc.meshes {
        take(mesh);
    }
    let (mut skipped, mut faces) = (0, 0);
    for b in &doc.breps {
        let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
        skipped += report.skipped.len();
        faces += report.faces;
        take(&mesh);
    }
    m.skipped = skipped;
    m.faces = faces;
    m
}

fn through_cadmpeg(name: &str, data: &[u8]) -> iron_core::Result<Document<f64>> {
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    iron_formats::cad::CadImporter::new(iron_formats::Format::FreeCad).read(data, &context)
}

fn row(file: &str, who: &str, m: &Measure) {
    eprintln!(
        "{file:<18} {who:<8} tris {:>6}  area {:>12.4}  volume {:>12.4}  bounds [{:.4} {:.4} {:.4}] .. [{:.4} {:.4} {:.4}]  materials {}  faces {}  skipped {}",
        m.triangles,
        m.area,
        m.volume,
        m.lo[0],
        m.lo[1],
        m.lo[2],
        m.hi[0],
        m.hi[1],
        m.hi[2],
        m.materials,
        m.faces,
        m.skipped
    );
}

// ---- building archives ---------------------------------------------------------------------

fn archive(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut z = ZipWriter::new();
    for (name, data) in entries {
        z.add(name, data, METHOD_STORED).unwrap();
    }
    z.finish()
}

fn shape_prop(file: &str) -> String {
    format!(
        r#"<Property name="Shape" type="Part::PropertyPartShape"><Part file="{file}"/></Property>"#
    )
}

fn document_xml(objects: &[(&str, &str, Vec<String>)]) -> String {
    let (mut decl, mut body) = (String::new(), String::new());
    for (name, kind, props) in objects {
        decl.push_str(&format!(r#"<Object type="{kind}" name="{name}"/>"#));
        body.push_str(&format!(
            r#"<Object name="{name}"><Properties Count="{}">{}</Properties></Object>"#,
            props.len(),
            props.concat()
        ));
    }
    format!(
        r#"<Document SchemaVersion="4" FileVersion="1"><Objects Count="{0}">{decl}</Objects><ObjectData Count="{0}">{body}</ObjectData></Document>"#,
        objects.len()
    )
}

fn gui_xml(providers: &[(&str, Vec<String>)]) -> String {
    let mut s = format!(
        r#"<Document SchemaVersion="1"><ViewProviderData Count="{}">"#,
        providers.len()
    );
    for (name, props) in providers {
        s.push_str(&format!(
            r#"<ViewProvider name="{name}"><Properties Count="{}">{}</Properties></ViewProvider>"#,
            props.len(),
            props.concat()
        ));
    }
    s.push_str(r#"</ViewProviderData><Camera settings=""/></Document>"#);
    s
}

fn visibility(v: bool) -> String {
    format!(
        r#"<Property name="Visibility" type="App::PropertyBool"><Bool value="{v}"/></Property>"#
    )
}

/// One object whose `Shape` is the shape file. FreeCAD (and cadmpeg) name a
/// binary shape `*.bin` and a text one `*.brp`; the port goes by the header.
fn wrapped(shape: &[u8]) -> Vec<u8> {
    let head = String::from_utf8_lossy(&shape[..shape.len().min(64)]).into_owned();
    let file = if head.contains("Open CASCADE") {
        "Shape.Shape.bin"
    } else {
        "Shape.Shape.brp"
    };
    let xml = document_xml(&[("Shape", "Part::Feature", vec![shape_prop(file)])]);
    archive(&[("Document.xml", xml.as_bytes()), (file, shape)])
}

// ---- comparing --------------------------------------------------------------------------------

/// Compare the two readers on one archive; returns (cadmpeg, port).
fn compare(name: &str, bytes: &[u8]) -> (Option<Measure>, Measure) {
    let theirs = match through_cadmpeg(name, bytes) {
        Ok(d) => Some(measure(&d)),
        Err(e) => {
            eprintln!("{name:<18} cadmpeg  refused: {e}");
            None
        }
    };
    let doc = iron_cad::freecad::read(bytes, name).unwrap_or_else(|e| panic!("{name}: {e}"));
    doc.validate().unwrap_or_else(|e| panic!("{name}: {e}"));
    let ours = measure(&doc);
    if let Some(t) = &theirs {
        row(name, "cadmpeg", t);
    }
    row(name, "port", &ours);
    (theirs, ours)
}

/// The port covers what cadmpeg reads: area within `area_tol` (relative) of
/// cadmpeg's, never short of it by more, and bounds within 1 % of the extent.
fn covers(ours: &Measure, theirs: &Measure, area_tol: f64) {
    assert!(
        ours.area >= theirs.area * (1.0 - area_tol),
        "port area {} < cadmpeg {}",
        ours.area,
        theirs.area
    );
    for k in 0..3 {
        let slack = 1e-3 + 0.01 * (theirs.hi[k] - theirs.lo[k]);
        assert!(ours.lo[k] <= theirs.lo[k] + slack, "axis {k} low");
        assert!(ours.hi[k] >= theirs.hi[k] - slack, "axis {k} high");
    }
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1.0)
}

// ---- the reference shape files ---------------------------------------------------------------------

#[test]
fn cheese_reads_the_same_as_cadmpeg_and_step() {
    let Some(shape) = data("cheese.brep") else {
        return;
    };
    let (theirs, ours) = compare("cheese.FCStd", &wrapped(&shape));
    assert_eq!(ours.skipped, 0, "the tessellator skipped faces");
    // The same part read from STEP: area 2255.596, volume 5911.08.
    assert!(close(ours.area, 2255.596, 1e-5), "area {}", ours.area);
    assert!(close(ours.volume, 5911.08, 1e-5), "volume {}", ours.volume);
    if let Some(t) = theirs {
        covers(&ours, &t, 0.01);
    }
}

#[test]
fn the_f3d_shapes_read_the_same_as_cadmpeg() {
    for name in ["f3d.brep", "f3d.bin.brep"] {
        let Some(shape) = data(name) else {
            continue;
        };
        let (theirs, ours) = compare(name, &wrapped(&shape));
        assert_eq!(ours.skipped, 0, "{name}: the tessellator skipped faces");
        assert!(ours.triangles > 0, "{name}");
        assert!(
            close(ours.area, 55.0189, 1e-5),
            "{name}: area {}",
            ours.area
        );
        if let Some(t) = theirs {
            covers(&ours, &t, 0.01);
        }
    }
}

#[test]
fn the_brep_reader_alone_reads_the_same_as_the_wrapped_one() {
    for name in ["cheese.brep", "f3d.brep", "f3d.bin.brep"] {
        let Some(shape) = data(name) else {
            continue;
        };
        let bare = iron_cad::brep::read(&shape, name).unwrap();
        let wrap = iron_cad::freecad::read(&wrapped(&shape), name).unwrap();
        let (a, b) = (measure(&bare), measure(&wrap));
        assert_eq!(a.triangles, b.triangles, "{name}");
        assert!(close(a.area, b.area, 1e-12), "{name}");
    }
}

// ---- hand-built documents on f3d.brep -----------------------------------------------------------------

fn part_with(shape: &[u8], placement: &str, gui: Option<String>) -> Vec<u8> {
    let xml = document_xml(&[
        (
            "Part",
            "App::Part",
            vec![
                r#"<Property name="Group" type="App::PropertyLinkList"><LinkList count="2"><Link value="Shown"/><Link value="Hidden"/></LinkList></Property>"#.to_string(),
                placement.to_string(),
            ],
        ),
        ("Shown", "Part::Feature", vec![shape_prop("Shown.brp")]),
        ("Hidden", "Part::Feature", vec![shape_prop("Hidden.brp")]),
    ]);
    let mut entries: Vec<(&str, Vec<u8>)> = vec![
        ("Document.xml", xml.into_bytes()),
        ("Shown.brp", shape.to_vec()),
        ("Hidden.brp", shape.to_vec()),
    ];
    if let Some(g) = gui {
        entries.push(("GuiDocument.xml", g.into_bytes()));
    }
    let refs: Vec<(&str, &[u8])> = entries.iter().map(|(n, d)| (*n, d.as_slice())).collect();
    archive(&refs)
}

#[test]
fn a_placed_container_hides_and_colours_what_it_holds() {
    let Some(shape) = data("f3d.brep") else {
        return;
    };
    let placement = r#"<Property name="Placement" type="App::PropertyPlacement"><PropertyPlacement Px="100" Py="0" Pz="0" Q0="0" Q1="0" Q2="0" Q3="1"/></Property>"#;
    let gui = gui_xml(&[
        ("Shown", vec![visibility(true), r#"<Property name="ShapeColor" type="App::PropertyColor"><PropertyColor value="4278190335"/></Property>"#.to_string()]),
        ("Hidden", vec![visibility(false)]),
    ]);
    let bytes = part_with(&shape, placement, Some(gui));
    let (theirs, ours) = compare("placed.FCStd", &bytes);
    // cadmpeg leaves the container's placement on the occurrence and meshes
    // the shape where it is stored; the port applies it. The shape spans x in
    // [-2, 2], so the placed one spans [98, 102], and the hidden object is
    // left out (one copy's area).
    assert!(
        ours.lo[0] > 97.0 && ours.hi[0] < 103.0,
        "{:?} {:?}",
        ours.lo,
        ours.hi
    );
    assert!(close(ours.area, 55.0189, 1e-5), "area {}", ours.area);
    assert_eq!(ours.skipped, 0);
    // The shape colour is a material of its own: red, stored linear.
    let doc = iron_cad::freecad::read(&bytes, "placed.FCStd").unwrap();
    assert!(
        doc.materials
            .iter()
            .any(|m| m.base_color[0] > 0.99 && m.base_color[1] == 0.0 && m.base_color[2] == 0.0)
    );
    if let Some(t) = theirs {
        assert!(t.area > 0.0);
    }
}

#[test]
fn everything_hidden_is_refused_by_the_port() {
    let Some(shape) = data("f3d.brep") else {
        return;
    };
    let gui = gui_xml(&[
        ("Shown", vec![visibility(false)]),
        ("Hidden", vec![visibility(false)]),
    ]);
    let bytes = part_with(&shape, "", Some(gui));
    assert!(iron_cad::freecad::read(&bytes, "hidden.FCStd").is_err());
}

#[test]
fn refusals_are_clean() {
    for bytes in [&b""[..], b"PK\x03\x04", b"not an archive"] {
        assert!(iron_cad::freecad::read(bytes, "x.FCStd").is_err());
    }
    let empty = archive(&[("Other.txt", b"x")]);
    assert!(iron_cad::freecad::read(&empty, "x.FCStd").is_err());
}

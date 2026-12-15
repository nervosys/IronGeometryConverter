//! Write one valid file per writable format, as a seed corpus for `fuzz/`.
//!
//! Random bytes almost never get past a magic number. Left to itself a fuzzer
//! spends most of its budget rediscovering that `IRONGEOM` and `solid ` are
//! the ways in, and the parser *behind* the header — where the interesting
//! defects are — stays shallow. libFuzzer's answer is a corpus of valid inputs
//! to mutate, and the cheapest correct source of those is our own writers.
//!
//! ```sh
//! cargo run -p igc-formats --example write_seeds -- fuzz/corpus/read_detected
//! cargo run -p igc-formats --example write_seeds -- fuzz/corpus/read_as_format
//! ```
//!
//! A note on the second one. `read_as_format` takes `(Which, &[u8])` through
//! `arbitrary`, so a bare file is not a well-formed input for it: `arbitrary`
//! takes the enum's bytes from the *end* of the input. Seeding it with plain
//! files still works — they decode as some format with the body slightly
//! shortened — but it is a weaker seed than it looks, and that is worth knowing
//! rather than assuming the corpus is doing more than it is.
//!
//! The geometry is deliberately small and varied rather than large: a corpus
//! entry earns its place by reaching new code, not by being big, and libFuzzer
//! runs every entry on every iteration.

use igc_core::{CoordinateFrame, Vec3};
use igc_formats::{ExportContext, Format, Registry};
use igc_geom::{Document, GeometryRef, Node, PointCloud, primitives};

fn main() {
    let mut args = std::env::args().skip(1);
    let Some(directory) = args.next() else {
        eprintln!("usage: write_seeds <directory>");
        eprintln!("  writes one valid file per writable format, for use as a fuzz corpus");
        std::process::exit(2);
    };
    let directory = std::path::PathBuf::from(directory);
    if let Err(e) = std::fs::create_dir_all(&directory) {
        eprintln!("cannot create {}: {e}", directory.display());
        std::process::exit(1);
    }

    let registry = Registry::with_builtins();
    let context = ExportContext::default();

    // Several documents rather than one: a format's writer takes a different
    // path for a mesh than for a point cloud, and a corpus that only ever
    // carries one triangle never exercises the other.
    let documents: Vec<(&str, Document<f64>)> = vec![
        // Triangles, and the smallest closed solid the writers will produce.
        (
            "box",
            mesh_document(primitives::box_mesh::<f64>(Vec3::new(1.0, 2.0, 3.0))),
        ),
        // Quads, so the writers that special-case face arity take that branch.
        (
            "quads",
            mesh_document(primitives::box_quads::<f64>(Vec3::splat(1.0))),
        ),
        // An open surface: no volume, which several writers treat differently.
        (
            "plane",
            mesh_document(primitives::plane_mesh::<f64>(2.0, 2.0, 3, 3)),
        ),
        (
            "sphere",
            mesh_document(primitives::sphere_mesh::<f64>(1.0, 12, 8)),
        ),
        ("cloud", cloud_document()),
    ];

    let mut written = 0usize;
    let mut skipped = 0usize;
    // Every name this run writes, so a collision is caught by the set shrinking
    // rather than by trusting the counter that the writing loop keeps.
    let mut names = std::collections::BTreeSet::new();

    for format in registry.writable() {
        // Handled below through its path-based writer, which is the only way it
        // can be written. Leaving it in here would report it as skipped twice,
        // once for a reason that no longer applies.
        if format == Format::Igx {
            continue;
        }
        for (label, document) in &documents {
            match registry.write_as(format, document, &context) {
                Ok(bytes) => {
                    // Named by format, not by extension: `StlAscii` and
                    // `StlBinary` both claim `.stl`, as do the two PLY
                    // variants, so naming by extension silently overwrote one
                    // with the other. It cost ten seeds, and went unnoticed
                    // until the file count was compared against the tally.
                    let name = format!("{label}-{}.{}", format.name(), format.extension());
                    let path = directory.join(&name);
                    match std::fs::write(&path, &bytes) {
                        Ok(()) => {
                            println!("{name}: {} bytes", bytes.len());
                            names.insert(name);
                            written += 1;
                        }
                        Err(e) => {
                            eprintln!("{name}: cannot write: {e}");
                            std::process::exit(1);
                        }
                    }
                }
                // Not every writer accepts every document — a mesh format has
                // nothing to say about a point cloud. That is the writer being
                // correct, not a failure of this tool.
                Err(e) => {
                    println!("{}/{label}: skipped ({e})", format.name());
                    skipped += 1;
                }
            }
        }
    }

    // IGX declines `write_as` on purpose: an archive exists for models too large
    // to hold, so it is written to a path rather than materialised as bytes.
    // Seeding it needs the path-based writer, and it is worth the extra dozen
    // lines — IGX is where finding 8 in `docs/SECURITY-AUDIT.md` was, so a
    // corpus that skipped it would omit the one format with a known bomb.
    for (label, document) in &documents {
        let name = format!("{label}-{}.{}", Format::Igx.name(), Format::Igx.extension());
        let path = directory.join(&name);
        match igc_formats::igx::IgxExporter::default().write_path(document, &path) {
            Ok(()) => match std::fs::metadata(&path) {
                Ok(meta) => {
                    println!("{name}: {} bytes", meta.len());
                    names.insert(name);
                    written += 1;
                }
                Err(e) => {
                    eprintln!("{name}: written but unreadable: {e}");
                    std::process::exit(1);
                }
            },
            Err(e) => {
                println!("igx/{label}: skipped ({e})");
                skipped += 1;
            }
        }
    }

    println!(
        "\n{written} seeds written to {}, {skipped} combinations skipped",
        directory.display()
    );

    // A silent success that produced nothing is the failure mode worth guarding
    // against: it would leave the corpus empty and the fuzzing looking done.
    if written == 0 {
        eprintln!("no seeds were written — the corpus would be empty");
        std::process::exit(1);
    }

    // Check the tally against the *distinct names* this run wrote, not against
    // the contents of the directory. The first version of this tool reported 68
    // seeds into a directory holding 58, because two formats sharing an
    // extension overwrote each other — a count kept by the loop doing the
    // writing cannot catch that.
    //
    // Counting the directory instead was the obvious fix and the wrong one: a
    // corpus is normally re-seeded after libFuzzer has already grown it to
    // thousands of entries, so that check failed on the ordinary case. Distinct
    // names catches the collision without assuming the directory is ours alone.
    if names.len() != written {
        eprintln!(
            "{written} seeds written but only {} distinct names — \
             seeds are overwriting each other",
            names.len()
        );
        std::process::exit(1);
    }

    let unwritable: Vec<&str> = Format::ALL
        .iter()
        .filter(|f| !registry.can_write(**f))
        .map(|f| f.name())
        .collect();
    if !unwritable.is_empty() {
        println!(
            "note: no writer for {}, so the corpus cannot seed {} \
             — those parsers are reached only by mutation",
            unwritable.join(", "),
            if unwritable.len() == 1 { "it" } else { "them" }
        );
    }
}

fn mesh_document(mesh: igc_geom::Mesh<f64>) -> Document<f64> {
    let mut document = Document::new(CoordinateFrame::CAD_MM);
    let id = document.add_mesh(mesh);
    let mut node = Node::new("seed");
    node.geometry.push(GeometryRef::Mesh(id));
    document.scene.add(node, None).expect("root node");
    document
}

fn cloud_document() -> Document<f64> {
    let cloud = PointCloud::from_points(
        (0..64)
            .map(|i| {
                let t = i as f64 / 64.0 * std::f64::consts::TAU;
                Vec3::new(t.cos(), t.sin(), t * 0.1)
            })
            .collect::<Vec<_>>(),
    );
    let mut document = Document::new(CoordinateFrame::CAD_MM);
    let id = document.add_cloud(cloud);
    let mut node = Node::new("seed");
    node.geometry.push(GeometryRef::PointCloud(id));
    document.scene.add(node, None).expect("root node");
    document
}

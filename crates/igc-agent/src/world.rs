//! The engine, as something an agent can drive.

use crate::schema::{FILE_OPERATIONS, concepts, facts, ontology, sandboxed_ontology};
use igc_core::{CoordinateFrame, EntityId, Mat4, Quat, Transform, Vec3};
use igc_formats::postprocess::{Pipeline, Step};
use igc_formats::{ImportContext, Registry};
use igc_geom::{Adjacency, Document, GeometryRef, Mesh, primitives};
use igc_ontology::{Action, Instance, Observation, Ontology, Outcome, Value, World};
use std::path::{Component, Path, PathBuf};

/// How many undo levels to keep.
///
/// Undo here is a document snapshot, which is simple and exactly correct. The
/// cost is memory proportional to depth times model size, so the depth is
/// bounded rather than unlimited — an agent exploring a large model would
/// otherwise accumulate gigabytes of history it will never use.
const MAX_HISTORY: usize = 32;

/// A live document, drivable through the ontology.
pub struct GeometryWorld {
    ontology: Ontology,
    document: Document<f64>,
    registry: Registry,
    undo_stack: Vec<Document<f64>>,
    redo_stack: Vec<Document<f64>>,
    /// Directory that paths resolve against, and — unless
    /// [`allow_paths_outside_working_dir`](Self::allow_paths_outside_working_dir)
    /// is set — the boundary they may not leave.
    pub working_dir: Option<PathBuf>,
    /// Whether a path may resolve outside [`working_dir`](Self::working_dir).
    ///
    /// Off by default, because the containment is the whole reason an operator
    /// sets a working directory. `Path::join` does not provide it on its own:
    /// handed an absolute path it discards the base entirely, so `working_dir`
    /// would read as a jail while being only a default.
    ///
    /// Set it when the caller genuinely means to write wherever it is told —
    /// a local CLI run, say, where the filesystem is already the user's own.
    pub allow_paths_outside_working_dir: bool,
    /// Whether file operations are permitted at all.
    ///
    /// Off by default in a sandbox: an agent driving this world over a network
    /// should be able to build and measure geometry without also being able to
    /// read the filesystem.
    pub allow_file_access: bool,
}

impl Default for GeometryWorld {
    fn default() -> Self {
        Self::new()
    }
}

impl GeometryWorld {
    pub fn new() -> Self {
        Self {
            ontology: ontology(),
            document: Document::new(CoordinateFrame::CAD_MM),
            registry: Registry::with_builtins(),
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            working_dir: None,
            allow_paths_outside_working_dir: false,
            allow_file_access: true,
        }
    }

    /// A world that cannot touch the filesystem.
    ///
    /// Its ontology omits the file operations entirely rather than listing them
    /// and refusing every call, so an agent reading the schema sees only what it
    /// can actually do.
    pub fn sandboxed() -> Self {
        Self {
            ontology: sandboxed_ontology(),
            allow_file_access: false,
            ..Self::new()
        }
    }

    pub fn document(&self) -> &Document<f64> {
        &self.document
    }

    pub fn document_mut(&mut self) -> &mut Document<f64> {
        &mut self.document
    }

    /// Replace the document, discarding history.
    pub fn set_document(&mut self, document: Document<f64>) {
        self.document = document;
        self.undo_stack.clear();
        self.redo_stack.clear();
    }

    /// Snapshot the document before a mutating operation.
    fn checkpoint(&mut self) {
        self.undo_stack.push(self.document.clone());
        if self.undo_stack.len() > MAX_HISTORY {
            self.undo_stack.remove(0);
        }
        // A new edit invalidates the redo branch, as in every editor.
        self.redo_stack.clear();
    }

    /// Turn a caller-supplied path into one this world is willing to touch.
    ///
    /// With a `working_dir` set, this is containment rather than convenience.
    /// It cannot be done with `join` alone, for two reasons that are easy to
    /// miss: `Path::join` **discards the base entirely** when the argument is
    /// absolute, and it does nothing about `..`, so `join` would happily hand
    /// back a path above the directory it was supposed to resolve within.
    ///
    /// The normalisation is lexical, not `canonicalize`, because most of these
    /// paths are being *written* and so do not exist yet — `canonicalize` would
    /// fail on exactly the case that matters. Lexical resolution is the right
    /// tool for a path with no file behind it, and its known gap is symlinks:
    /// a link already inside the working directory can still point outside it.
    /// Containment here is against a caller naming a path, not against an
    /// attacker who can already create links in the operator's directory.
    fn resolve_path(&self, path: &str) -> Result<PathBuf, String> {
        let Some(dir) = &self.working_dir else {
            return Ok(PathBuf::from(path));
        };
        if self.allow_paths_outside_working_dir {
            return Ok(dir.join(path));
        }

        let candidate = Path::new(path);
        let mut resolved = PathBuf::new();
        for component in candidate.components() {
            match component {
                Component::Normal(part) => resolved.push(part),
                // `./x` means `x`.
                Component::CurDir => {}
                Component::ParentDir => {
                    // `pop` returning false means there is nothing left to
                    // climb out of, so this `..` would leave the directory.
                    if !resolved.pop() {
                        return Err(format!(
                            "`{path}` climbs above the working directory; \
                             paths must stay inside it"
                        ));
                    }
                }
                // A root or a drive prefix is what makes `join` throw the base
                // away. Refuse it by name, so the caller is told what happened
                // rather than quietly written somewhere else.
                Component::RootDir | Component::Prefix(_) => {
                    return Err(format!(
                        "`{path}` is absolute; paths are resolved inside the \
                         working directory"
                    ));
                }
            }
        }
        Ok(dir.join(resolved))
    }

    fn mesh_id(&self, raw: i64) -> Option<EntityId> {
        let id = EntityId::new(raw.max(0) as u64);
        self.document.mesh(id).map(|_| id)
    }
}

/// The frames an agent can name.
fn frame_from_name(name: &str) -> Option<CoordinateFrame> {
    Some(match name {
        "gltf" => CoordinateFrame::GLTF,
        "blender" => CoordinateFrame::BLENDER,
        "unreal" => CoordinateFrame::UNREAL,
        "unity" => CoordinateFrame::UNITY,
        "isaac_sim" => CoordinateFrame::ISAAC_SIM,
        "cad_mm" => CoordinateFrame::CAD_MM,
        "unitless_z_up" => CoordinateFrame::UNITLESS_Z_UP,
        _ => return None,
    })
}

impl World for GeometryWorld {
    fn ontology(&self) -> &Ontology {
        &self.ontology
    }

    fn observe(&self) -> Observation {
        let mut observation = Observation::default();

        for mesh in &self.document.meshes {
            let report = Adjacency::build(mesh).report(mesh);
            observation.add(
                concepts::MESH,
                Instance::new(mesh.id.raw(), mesh.name.clone())
                    .with("name", Value::Text(mesh.name.clone()))
                    .with("vertices", Value::Int(mesh.num_vertices() as i64))
                    .with("faces", Value::Int(mesh.num_faces() as i64))
                    .with("watertight", Value::Bool(report.is_watertight()))
                    .with(
                        "volume",
                        Value::Float(if report.is_watertight() {
                            mesh.signed_volume()
                        } else {
                            0.0
                        }),
                    )
                    .with("area", Value::Float(mesh.surface_area())),
            );
        }

        for cloud in &self.document.clouds {
            observation.add(
                concepts::POINT_CLOUD,
                Instance::new(cloud.id.raw(), cloud.name.clone())
                    .with("name", Value::Text(cloud.name.clone()))
                    .with("points", Value::Int(cloud.len() as i64)),
            );
        }

        for brep in &self.document.breps {
            let statistics = brep.statistics();
            observation.add(
                concepts::BREP,
                Instance::new(brep.id.raw(), brep.name.clone())
                    .with("name", Value::Text(brep.name.clone()))
                    .with("faces", Value::Int(statistics.faces as i64))
                    .with(
                        "analytic_faces",
                        Value::Int(statistics.analytic_faces as i64),
                    ),
            );
        }

        for material in &self.document.materials {
            observation.add(
                concepts::MATERIAL,
                Instance::new(material.id.raw(), material.name.clone())
                    .with("name", Value::Text(material.name.clone())),
            );
        }

        for (index, node) in self.document.scene.nodes.iter().enumerate() {
            observation.add(
                concepts::NODE,
                Instance::new(index as u64, node.name.clone())
                    .with("name", Value::Text(node.name.clone())),
            );
        }

        let statistics = self.document.statistics();
        let bounds = self.document.bounds();
        observation.set_fact(facts::UNIT, Value::Text(statistics.unit.to_string()));
        observation.set_fact(
            facts::UP_AXIS,
            Value::Text(format!("{:?}", self.document.frame.up)),
        );
        observation.set_fact(facts::VERTICES, Value::Int(statistics.vertices as i64));
        observation.set_fact(facts::FACES, Value::Int(statistics.faces as i64));
        observation.set_fact(
            facts::SIZE,
            Value::Float(if bounds.is_empty() {
                0.0
            } else {
                bounds.diagonal()
            }),
        );
        observation.set_fact(
            facts::WATERTIGHT,
            Value::Bool(
                !self.document.meshes.is_empty()
                    && self
                        .document
                        .meshes
                        .iter()
                        .all(|m| Adjacency::build(m).is_watertight()),
            ),
        );

        observation.history.can_undo = !self.undo_stack.is_empty();
        observation.history.can_redo = !self.redo_stack.is_empty();
        observation
    }

    fn perform(&mut self, action: &Action) -> Outcome {
        // Checked before the operation is looked up, because a sandboxed world
        // does not carry these in its ontology at all — so reaching here means
        // the caller bypassed the schema, and the answer it deserves is why the
        // operation is unavailable, not that it does not exist.
        if FILE_OPERATIONS.contains(&action.operation.as_str()) && !self.allow_file_access {
            return Outcome::refused(
                "this world has no filesystem access; build geometry with `add_primitive` instead",
            );
        }

        let Some(def) = self.ontology.operation_named(&action.operation).cloned() else {
            return Outcome::failed(format!("unimplemented operation `{}`", action.operation));
        };

        match action.operation.as_str() {
            // ------------------------------------------------------ inspection
            "describe" => {
                let statistics = self.document.statistics();
                let bounds = self.document.bounds();
                let mut message = statistics.summary();
                if !bounds.is_empty() {
                    let e = bounds.extents();
                    message.push_str(&format!(
                        "; {:.4} x {:.4} x {:.4} {}",
                        e.x(),
                        e.y(),
                        e.z(),
                        statistics.unit
                    ));
                }
                Outcome::ok(message)
                    .with_data("meshes", Value::Int(statistics.meshes as i64))
                    .with_data("vertices", Value::Int(statistics.vertices as i64))
                    .with_data("faces", Value::Int(statistics.faces as i64))
                    .with_data("unit", Value::Text(statistics.unit.to_string()))
            }

            "formats" => {
                let capabilities = self.registry.capabilities();
                let lines: Vec<String> = capabilities
                    .iter()
                    .map(|c| {
                        format!(
                            "{:<12} {}{}  {}",
                            c.format,
                            if c.can_read { "read " } else { "     " },
                            if c.can_write { "write" } else { "     " },
                            c.carries
                        )
                    })
                    .collect();
                Outcome::ok(lines.join("\n")).with_data(
                    "formats",
                    Value::List(
                        capabilities
                            .iter()
                            .map(|c| Value::Text(c.format.clone()))
                            .collect(),
                    ),
                )
            }

            "inspect_mesh" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let mesh = self.document.mesh(id).expect("resolved above");
                let report = Adjacency::build(mesh).report(mesh);
                let suggestions: Vec<Value> = igc_formats::postprocess::suggest(mesh)
                    .iter()
                    .map(|s| Value::Text(s.name().to_string()))
                    .collect();

                let mut message = report.summary();
                if !suggestions.is_empty() {
                    let names: Vec<String> = suggestions
                        .iter()
                        .filter_map(|v| v.as_text().map(str::to_string))
                        .collect();
                    message.push_str(&format!(
                        "; postprocess with [{}] would address this",
                        names.join(", ")
                    ));
                }

                Outcome::ok(message)
                    .with_data("watertight", Value::Bool(report.is_watertight()))
                    .with_data("boundary_edges", Value::Int(report.boundary_edges as i64))
                    .with_data(
                        "non_manifold_edges",
                        Value::Int(report.non_manifold_edges as i64),
                    )
                    .with_data("components", Value::Int(report.components as i64))
                    .with_data(
                        "genus",
                        report
                            .genus
                            .map_or(Value::Text("undefined".into()), Value::Int),
                    )
                    .with_data("suggested_steps", Value::List(suggestions))
            }

            "measure" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let mesh = self.document.mesh(id).expect("resolved above");
                let bounds = mesh.bounds();
                let area = mesh.surface_area();
                let volume = mesh.volume();
                let centroid = mesh.surface_centroid().unwrap_or(Vec3::zero());
                let unit = self.document.frame.unit.name();

                let volume_text = match &volume {
                    Ok(v) => format!("volume {v:.6} {unit}^3"),
                    // Saying why rather than reporting a number that is not the
                    // volume of anything.
                    Err(e) => format!("no volume ({e})"),
                };

                Outcome::ok(format!(
                    "area {area:.6} {unit}^2, {volume_text}, centroid ({:.4}, {:.4}, {:.4})",
                    centroid.x(),
                    centroid.y(),
                    centroid.z()
                ))
                .with_data("area", Value::Float(area))
                .with_data(
                    "volume",
                    volume
                        .map(Value::Float)
                        .unwrap_or(Value::Text("undefined".into())),
                )
                .with_data(
                    "centroid",
                    Value::Vec3([centroid.x(), centroid.y(), centroid.z()]),
                )
                .with_data(
                    "bounds_min",
                    Value::Vec3([bounds.min.x(), bounds.min.y(), bounds.min.z()]),
                )
                .with_data(
                    "bounds_max",
                    Value::Vec3([bounds.max.x(), bounds.max.y(), bounds.max.z()]),
                )
            }

            "history" => {
                let entries: Vec<Value> = self
                    .document
                    .provenance
                    .iter()
                    .map(|e| Value::Text(format!("{}: {}", e.operation, e.detail)))
                    .collect();
                let message = if entries.is_empty() {
                    "nothing has been done to this document".to_string()
                } else {
                    entries
                        .iter()
                        .filter_map(|v| v.as_text())
                        .collect::<Vec<_>>()
                        .join("\n")
                };
                Outcome::ok(message).with_data("entries", Value::List(entries))
            }

            // ----------------------------------------------------------- input
            "import" => {
                let Some(path) = action.text(&def, "path") else {
                    return Outcome::refused("no path given");
                };
                let path = match self.resolve_path(path) {
                    Ok(resolved) => resolved,
                    Err(refusal) => return Outcome::refused(refusal),
                };
                // Read from the action itself rather than through the declared
                // default: an assumption the caller did not make must not
                // override a unit the file states for itself.
                let assume = action
                    .get("assume_frame")
                    .and_then(Value::as_text)
                    .and_then(frame_from_name);

                let bytes = match std::fs::read(&path) {
                    Ok(b) => b,
                    Err(e) => {
                        return Outcome::refused(format!("cannot read {}: {e}", path.display()));
                    }
                };
                let detection = match igc_formats::detect(&bytes, Some(&path)) {
                    Ok(d) => d,
                    Err(e) => return Outcome::refused(e.to_string()),
                };
                let mut context = ImportContext::for_path(&path);
                if let Some(frame) = assume {
                    context = context.assuming(frame);
                }

                match self.registry.read_as(detection.format, &bytes, &context) {
                    Ok(document) => {
                        self.checkpoint();
                        let statistics = document.statistics();
                        self.document = document;
                        Outcome::ok(format!(
                            "read as {} ({:?}: {}); {}",
                            detection.format.name(),
                            detection.confidence,
                            detection.reason,
                            statistics.summary()
                        ))
                        .with_data("format", Value::Text(detection.format.name().to_string()))
                        .with_data("vertices", Value::Int(statistics.vertices as i64))
                        .with_data("faces", Value::Int(statistics.faces as i64))
                    }
                    Err(e) if e.is_caller_correctable() => Outcome::refused(e.to_string()),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            "add_primitive" => {
                let shape = action.text(&def, "shape").unwrap_or("box").to_string();
                let size = action.vec3(&def, "size").unwrap_or([1.0, 1.0, 1.0]);
                let segments = action.int(&def, "segments").unwrap_or(32).max(3) as usize;

                let mesh: Mesh<f64> = match shape.as_str() {
                    "box" => primitives::box_mesh(Vec3::new(size[0], size[1], size[2])),
                    "sphere" => primitives::sphere_mesh(size[0], segments, segments.max(4) / 2),
                    "cylinder" => primitives::cylinder_mesh(size[0], size[2], segments),
                    "cone" => primitives::cone_mesh(size[0], size[2], segments),
                    "torus" => primitives::torus_mesh(
                        size[0],
                        size[1].min(size[0] * 0.99),
                        segments,
                        segments.max(6) / 2,
                    ),
                    "plane" => primitives::plane_mesh(size[0], size[2], segments, segments),
                    other => return Outcome::refused(format!("unknown shape `{other}`")),
                };

                self.checkpoint();
                let named = mesh.with_name(shape.clone());
                match self.document.add_mesh_node(named, None) {
                    Ok(id) => {
                        self.document
                            .record("add_primitive", format!("added a {shape}"));
                        Outcome::produced(format!("added a {shape}"), vec![id.raw()])
                            .with_data("mesh", Value::id(id.raw()))
                    }
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            // ---------------------------------------------------------- output
            "export" => {
                let Some(path) = action.text(&def, "path") else {
                    return Outcome::refused("no path given");
                };
                let path = match self.resolve_path(path) {
                    Ok(resolved) => resolved,
                    Err(refusal) => return Outcome::refused(refusal),
                };
                let extension = path
                    .extension()
                    .and_then(|e| e.to_str())
                    .unwrap_or_default();
                let Some(format) = igc_formats::Format::candidates_for_extension(extension).first()
                else {
                    return Outcome::refused(format!(
                        "`.{extension}` is not a format this build can write; ask `formats` for the list"
                    ));
                };

                let warnings = self
                    .registry
                    .conversion_warnings(igc_formats::Format::Igx, *format);
                match self.registry.write_path(&self.document, &path) {
                    Ok(written) => {
                        let mut message = format!("wrote {} as {}", path.display(), written.name());
                        if !warnings.is_empty() {
                            message.push_str(&format!(
                                "\nlost in conversion: {}",
                                warnings.join("; ")
                            ));
                        }
                        Outcome::ok(message)
                            .with_data("format", Value::Text(written.name().to_string()))
                            .with_data(
                                "warnings",
                                Value::List(warnings.into_iter().map(Value::Text).collect()),
                            )
                    }
                    Err(e) if e.is_caller_correctable() => Outcome::refused(e.to_string()),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            "convert_frame" => {
                let Some(frame) = action.text(&def, "frame").and_then(frame_from_name) else {
                    return Outcome::refused("unknown coordinate frame");
                };
                let before = self.document.frame;
                self.checkpoint();
                match self.document.convert_frame(frame) {
                    Ok(()) => {
                        let detail = self
                            .document
                            .provenance
                            .last()
                            .filter(|e| e.operation == "convert_frame")
                            .map(|e| e.detail.clone())
                            .unwrap_or_else(|| "already in that frame".into());
                        Outcome::ok(format!(
                            "{} -> {}: {detail}",
                            before.unit.name(),
                            frame.unit.name()
                        ))
                    }
                    Err(e) => Outcome::refused(e.to_string()),
                }
            }

            // ---------------------------------------------------------- repair
            "postprocess" => {
                let Some(Value::List(items)) = action.resolve(&def, "steps") else {
                    return Outcome::refused("no steps given");
                };
                let mut steps = Vec::new();
                for item in items {
                    let Some(name) = item.as_text() else {
                        return Outcome::refused("a step must be named as text");
                    };
                    let Some(step) = Step::from_name(name) else {
                        return Outcome::refused(format!("there is no step `{name}`"));
                    };
                    steps.push(step);
                }

                self.checkpoint();
                match Pipeline::new(steps).apply(&mut self.document) {
                    Ok(report) => Outcome::ok(report.summary())
                        .with_data("changed", Value::Bool(report.changed_anything())),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            "prepare_for" => {
                let target = action
                    .text(&def, "target")
                    .unwrap_or("faithful")
                    .to_string();
                let pipeline = match target.as_str() {
                    "rendering" => Pipeline::for_rendering(),
                    "printing" => Pipeline::for_printing(),
                    "simulation" => Pipeline::for_simulation(),
                    "faithful" => Pipeline::faithful(),
                    other => return Outcome::refused(format!("unknown target `{other}`")),
                };

                self.checkpoint();
                match pipeline.apply(&mut self.document) {
                    Ok(report) => {
                        Outcome::ok(format!("prepared for {target}: {}", report.summary()))
                            .with_data("changed", Value::Bool(report.changed_anything()))
                    }
                    Err(e) if e.is_caller_correctable() => Outcome::refused(e.to_string()),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            "transform" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let translate = action.vec3(&def, "translate").unwrap_or([0.0; 3]);
                let scale = action.vec3(&def, "scale").unwrap_or([1.0; 3]);
                let axis = action.vec3(&def, "rotate_axis").unwrap_or([0.0, 0.0, 1.0]);
                let degrees = action.float(&def, "rotate_degrees").unwrap_or(0.0);

                let transform = Transform {
                    translation: Vec3::new(translate[0], translate[1], translate[2]),
                    rotation: Quat::from_axis_angle(
                        Vec3::new(axis[0], axis[1], axis[2]),
                        degrees.to_radians(),
                    ),
                    scale: Vec3::new(scale[0], scale[1], scale[2]),
                };

                self.checkpoint();
                let matrix: Mat4<f64> = transform.to_mat4();
                if let Some(mesh) = self.document.mesh_mut(id) {
                    mesh.transform(&matrix);
                }
                self.document.record(
                    "transform",
                    format!("moved mesh #{} by {transform:?}", id.raw()),
                );
                Outcome::ok("transformed")
            }

            // -------------------------------------------------------- geometry
            "smooth" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let iterations = action.int(&def, "iterations").unwrap_or(5).max(1) as usize;
                let method = action.text(&def, "method").unwrap_or("taubin").to_string();

                self.checkpoint();
                let Some(mesh) = self.document.mesh_mut(id) else {
                    return Outcome::failed("the mesh disappeared");
                };
                let before = igc_ops::smooth::laplacian_energy(mesh);

                let result = match method.as_str() {
                    "taubin" => igc_ops::taubin(mesh, iterations, 0.5, -0.53),
                    "laplacian" => {
                        igc_ops::laplacian(mesh, iterations, 0.5, igc_ops::Weighting::Uniform)
                    }
                    "cotangent" => {
                        igc_ops::laplacian(mesh, iterations, 0.5, igc_ops::Weighting::Cotangent)
                    }
                    other => return Outcome::refused(format!("unknown method `{other}`")),
                };
                if let Err(e) = result {
                    return Outcome::failed(e.to_string());
                }

                let after = igc_ops::smooth::laplacian_energy(mesh);
                self.document
                    .record("smooth", format!("{iterations} {method} iteration(s)"));
                Outcome::ok(format!(
                    "{method} smoothing, {iterations} iteration(s): surface energy {before:.6} -> {after:.6}"
                ))
                .with_data("energy_before", Value::Float(before))
                .with_data("energy_after", Value::Float(after))
            }

            "optimize" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let smoothness = action.float(&def, "smoothness").unwrap_or(1.0);
                let even_edges = action.float(&def, "even_edges").unwrap_or(0.0);
                let hold_volume = action.float(&def, "hold_volume").unwrap_or(0.0);
                let iterations = action.int(&def, "iterations").unwrap_or(100).max(1) as usize;
                let pin_boundary = action.bool(&def, "pin_boundary").unwrap_or(true);

                if smoothness == 0.0 && even_edges == 0.0 && hold_volume == 0.0 {
                    return Outcome::refused(
                        "every term is weighted zero, so there is nothing to optimise; \
                         give a non-zero weight to at least one",
                    );
                }

                self.checkpoint();
                let Some(mesh) = self.document.mesh_mut(id) else {
                    return Outcome::failed("the mesh disappeared");
                };

                let mut objective = igc_ops::Objective::new();
                if smoothness > 0.0 {
                    objective = objective.smoothness(smoothness);
                }
                if even_edges > 0.0 {
                    objective = objective.even_edges(even_edges);
                }
                if hold_volume > 0.0 {
                    objective = objective.target_volume(hold_volume, mesh.signed_volume());
                }

                let constraints = if pin_boundary {
                    igc_ops::Constraints::pinning_boundary(mesh)
                } else {
                    igc_ops::Constraints::default()
                };
                let settings = igc_ops::AdamSettings {
                    iterations,
                    ..Default::default()
                };

                match igc_ops::minimize_objective(mesh, &objective, settings, &constraints) {
                    Ok(report) => {
                        let summary = report.summary();
                        self.document.record("optimize", summary.clone());
                        Outcome::ok(summary)
                            .with_data("initial_loss", Value::Float(report.initial_loss))
                            .with_data("final_loss", Value::Float(report.final_loss))
                            .with_data("converged", Value::Bool(report.converged))
                            .with_data("iterations", Value::Int(report.iterations_run as i64))
                    }
                    Err(e) if e.is_caller_correctable() => Outcome::refused(e.to_string()),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            "sample_surface" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let Some(directory) = action.text(&def, "directory") else {
                    return Outcome::refused("no directory given");
                };
                let directory = match self.resolve_path(directory) {
                    Ok(resolved) => resolved,
                    Err(refusal) => return Outcome::refused(refusal),
                };
                let count = action.int(&def, "count").unwrap_or(0).max(0) as usize;
                let seed = action.int(&def, "seed").unwrap_or(0).max(0) as u64;
                let frame = canonical_frame(action.text(&def, "frame").unwrap_or("unit_cube"));
                let dtype = precision(action.text(&def, "precision").unwrap_or("f32"));
                let mesh = self.document.mesh(id).expect("resolved above");

                let normalization = match igc_encode::Normalization::fit(mesh, frame) {
                    Ok(n) => n,
                    Err(e) => return encoding_outcome(e),
                };
                let samples = match igc_encode::sample_surface(mesh, count, seed) {
                    Ok(s) => s,
                    Err(e) => return encoding_outcome(e),
                };
                let encoding = match igc_encode::encode_samples(&samples, &normalization, dtype) {
                    Ok(e) => e,
                    Err(e) => return encoding_outcome(e),
                };
                match encoding.write_to(&directory) {
                    Ok(_) => written_encoding(
                        &encoding,
                        &directory,
                        format!("{count} surface points"),
                        self.document.frame.unit.name(),
                    ),
                    Err(e) => encoding_outcome(e),
                }
            }

            "distance_field" | "occupancy_field" => {
                let signed = action.operation == "distance_field";

                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let Some(directory) = action.text(&def, "directory") else {
                    return Outcome::refused("no directory given");
                };
                let directory = match self.resolve_path(directory) {
                    Ok(resolved) => resolved,
                    Err(refusal) => return Outcome::refused(refusal),
                };
                let resolution = action.int(&def, "resolution").unwrap_or(64).max(0) as usize;
                let margin = action
                    .float(&def, "margin")
                    .unwrap_or(if signed { 0.1 } else { 0.0 });
                let frame = canonical_frame(action.text(&def, "frame").unwrap_or("unit_cube"));
                let dtype = precision(action.text(&def, "precision").unwrap_or("f32"));
                let mesh = self.document.mesh(id).expect("resolved above");

                let normalization = match igc_encode::Normalization::fit(mesh, frame) {
                    Ok(n) => n,
                    Err(e) => return encoding_outcome(e),
                };
                let field = match igc_encode::SignedDistance::build(mesh) {
                    Ok(f) => f,
                    Err(e) => return encoding_outcome(e),
                };
                let spec = igc_encode::GridSpec::new(resolution).with_half_extent(1.0 + margin);

                // The two grids differ in their value type, so they cannot share
                // a variable; they converge again at the encoding.
                let (encoding, what) = if signed {
                    let grid = match igc_encode::sdf_grid(mesh, spec, &normalization, &field) {
                        Ok(g) => g,
                        Err(e) => return encoding_outcome(e),
                    };
                    match igc_encode::encode_grid(&grid, dtype) {
                        Ok(e) => (e, format!("a {resolution}^3 signed distance field")),
                        Err(e) => return encoding_outcome(e),
                    }
                } else {
                    let grid = match igc_encode::occupancy_grid(spec, &normalization, &field) {
                        Ok(g) => g,
                        Err(e) => return encoding_outcome(e),
                    };
                    let solid = grid.values.iter().sum::<f64>() / grid.len().max(1) as f64;
                    match igc_encode::encode_grid(&grid, igc_encode::Dtype::F32) {
                        Ok(e) => (
                            e,
                            format!(
                                "a {resolution}^3 occupancy grid, {:.1}% solid",
                                solid * 100.0
                            ),
                        ),
                        Err(e) => return encoding_outcome(e),
                    }
                };

                match encoding.write_to(&directory) {
                    Ok(_) => written_encoding(
                        &encoding,
                        &directory,
                        what,
                        self.document.frame.unit.name(),
                    ),
                    Err(e) => encoding_outcome(e),
                }
            }

            "mass_properties" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let density = action.float(&def, "density").unwrap_or(1.0);
                let mesh = self.document.mesh(id).expect("resolved above");

                let properties = match igc_ops::mass_properties(mesh, density) {
                    Ok(p) => p,
                    Err(e) if e.is_caller_correctable() => return Outcome::refused(e.to_string()),
                    Err(e) => return Outcome::failed(e.to_string()),
                };
                let principal = igc_ops::principal_axes(&properties.inertia);
                let unit = self.document.frame.unit.name();
                let centre = properties.centre_of_mass;

                let mut message = format!(
                    "mass {:.6} (density {density} x volume {:.6} {unit}^3), \
                     centre of mass ({:.4}, {:.4}, {:.4})",
                    properties.mass,
                    properties.volume,
                    centre.x(),
                    centre.y(),
                    centre.z()
                );
                message.push_str(&format!(
                    "\nprincipal moments {:.6}, {:.6}, {:.6}",
                    principal.moments[0], principal.moments[1], principal.moments[2]
                ));
                if principal.is_axisymmetric(1e-3) {
                    // Worth saying: an integrator that assumes a preferred
                    // orientation about the long axis will drift on such a body.
                    message.push_str("; inertially axisymmetric, so it has no preferred orientation about that axis");
                }

                // The tensor is reported row by row, because a rigid-body API
                // asks for exactly these six independent numbers.
                let row = |r: usize| {
                    Value::Vec3([
                        properties.inertia.at(r, 0),
                        properties.inertia.at(r, 1),
                        properties.inertia.at(r, 2),
                    ])
                };

                Outcome::ok(message)
                    .with_data("mass", Value::Float(properties.mass))
                    .with_data("volume", Value::Float(properties.volume))
                    .with_data(
                        "centre_of_mass",
                        Value::Vec3([centre.x(), centre.y(), centre.z()]),
                    )
                    .with_data("inertia", Value::List(vec![row(0), row(1), row(2)]))
                    .with_data("principal_moments", Value::Vec3(principal.moments))
                    .with_data(
                        "principal_axes",
                        Value::List(
                            principal
                                .axes
                                .iter()
                                .map(|a| Value::Vec3([a.x(), a.y(), a.z()]))
                                .collect(),
                        ),
                    )
                    .with_data("axisymmetric", Value::Bool(principal.is_axisymmetric(1e-3)))
            }

            "mesh_quality" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let threshold = action
                    .float(&def, "threshold")
                    .unwrap_or(igc_ops::quality::DEFAULT_THRESHOLD);
                let mesh = self.document.mesh(id).expect("resolved above");
                let report = igc_ops::quality_report(mesh, threshold);

                Outcome::ok(report.summary())
                    .with_data("faces", Value::Int(report.faces as i64))
                    .with_data("worst_shape", Value::Float(report.worst_shape))
                    .with_data("mean_shape", Value::Float(report.mean_shape))
                    .with_data("worst_skewness", Value::Float(report.worst_skewness))
                    .with_data(
                        "worst_aspect_ratio",
                        Value::Float(report.worst_aspect_ratio),
                    )
                    .with_data("min_angle_degrees", Value::Float(report.min_angle_degrees))
                    .with_data("max_angle_degrees", Value::Float(report.max_angle_degrees))
                    .with_data("poor", Value::Int(report.poor as i64))
                    .with_data("caps", Value::Int(report.caps as i64))
                    .with_data("needles", Value::Int(report.needles as i64))
                    .with_data("slivers", Value::Int(report.slivers as i64))
                    .with_data("solver_ready", Value::Bool(report.is_solver_ready()))
                    .with_data(
                        "histogram",
                        Value::List(
                            report
                                .histogram
                                .iter()
                                .map(|n| Value::Int(*n as i64))
                                .collect(),
                        ),
                    )
            }

            "improve_quality" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let iterations = action.int(&def, "iterations").unwrap_or(100).max(1) as usize;
                let smoothness = action.float(&def, "smoothness").unwrap_or(0.05);
                let threshold = igc_ops::quality::DEFAULT_THRESHOLD;

                self.checkpoint();
                let Some(mesh) = self.document.mesh_mut(id) else {
                    return Outcome::refused("no mesh with that id");
                };
                let before = igc_ops::quality_report(mesh, threshold);
                match igc_ops::improve_quality(mesh, iterations, smoothness) {
                    Ok(_) => {}
                    Err(e) if e.is_caller_correctable() => return Outcome::refused(e.to_string()),
                    Err(e) => return Outcome::failed(e.to_string()),
                }
                let after = igc_ops::quality_report(mesh, threshold);

                Outcome::ok(format!(
                    "worst element {:.3} -> {:.3}, mean {:.3} -> {:.3}, poor elements {} -> {}",
                    before.worst_shape,
                    after.worst_shape,
                    before.mean_shape,
                    after.mean_shape,
                    before.poor,
                    after.poor
                ))
                .with_data("worst_shape_before", Value::Float(before.worst_shape))
                .with_data("worst_shape_after", Value::Float(after.worst_shape))
                .with_data("mean_shape_before", Value::Float(before.mean_shape))
                .with_data("mean_shape_after", Value::Float(after.mean_shape))
                .with_data("poor_before", Value::Int(before.poor as i64))
                .with_data("poor_after", Value::Int(after.poor as i64))
                .with_data("solver_ready", Value::Bool(after.is_solver_ready()))
            }

            "decimate" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let Some(target) = action.int(&def, "target_faces") else {
                    return Outcome::refused("no target face count given");
                };
                let method = action.text(&def, "method").unwrap_or("quadric").to_string();

                self.checkpoint();
                let Some(mesh) = self.document.mesh_mut(id) else {
                    return Outcome::failed("the mesh disappeared");
                };

                let report = match method.as_str() {
                    "quadric" => igc_ops::quadric_decimate(mesh, target.max(1) as usize),
                    "cluster" => {
                        // Clustering is parameterised by grid resolution rather
                        // than by face count, so the target is turned into a
                        // resolution: face count falls roughly with the square
                        // of the divisions, since the grid samples a surface.
                        let ratio =
                            (target as f64 / mesh.num_faces().max(1) as f64).clamp(1e-6, 1.0);
                        let divisions = (ratio.sqrt() * 64.0).round().max(1.0) as usize;
                        igc_ops::cluster_decimate(mesh, divisions)
                    }
                    other => return Outcome::refused(format!("unknown method `{other}`")),
                };

                match report {
                    Ok(report) => {
                        let summary = report.summary();
                        self.document.record("decimate", summary.clone());
                        Outcome::ok(summary)
                            .with_data("faces_before", Value::Int(report.faces_before as i64))
                            .with_data("faces_after", Value::Int(report.faces_after as i64))
                            .with_data("worst_deviation", Value::Float(report.worst_error.sqrt()))
                    }
                    Err(e) if e.is_caller_correctable() => Outcome::refused(e.to_string()),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            "subdivide" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                let levels = action.int(&def, "levels").unwrap_or(1).max(1) as usize;

                self.checkpoint();
                let Some(mesh) = self.document.mesh_mut(id) else {
                    return Outcome::failed("the mesh disappeared");
                };
                let before = mesh.num_faces();

                match igc_ops::loop_subdivide_n(mesh, levels) {
                    Ok(fine) => {
                        let after = fine.num_faces();
                        *mesh = fine;
                        let summary =
                            format!("subdivided {levels} level(s): {before} -> {after} faces");
                        self.document.record("subdivide", summary.clone());
                        Outcome::ok(summary)
                            .with_data("faces_before", Value::Int(before as i64))
                            .with_data("faces_after", Value::Int(after as i64))
                    }
                    Err(e) if e.is_caller_correctable() => Outcome::refused(e.to_string()),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            "compare" => {
                let (Some(a), Some(b)) = (
                    action.int(&def, "mesh").and_then(|r| self.mesh_id(r)),
                    action.int(&def, "reference").and_then(|r| self.mesh_id(r)),
                ) else {
                    return Outcome::refused(
                        "both `mesh` and `reference` must name existing meshes",
                    );
                };
                // A mesh compared against itself is not a mistake to be
                // refused: the answer is zero, and that is a useful thing for a
                // caller to be able to establish. Refusing it also made the
                // ontology inconsistent — the restriction was enforced in code
                // and undeclarable in the schema, which the conformance harness
                // correctly reported as a defect.

                let mesh = self.document.mesh(a).expect("resolved above").clone();
                let reference = self.document.mesh(b).expect("resolved above");
                let cloud = igc_geom::PointCloud::from_points(mesh.positions.clone());

                let mean = match igc_ops::chamfer_distance(reference, &cloud) {
                    Ok(v) => v,
                    Err(e) => return Outcome::refused(e.to_string()),
                };
                let worst = match igc_ops::hausdorff_one_sided(&mesh.positions, reference) {
                    Ok(v) => v,
                    Err(e) => return Outcome::refused(e.to_string()),
                };
                let unit = self.document.frame.unit.name();

                Outcome::ok(format!(
                    "mean squared deviation {mean:.9}, worst single deviation {worst:.6} {unit}"
                ))
                .with_data("mean_squared", Value::Float(mean))
                .with_data("max_deviation", Value::Float(worst))
            }

            // --------------------------------------------------------- storage
            "tile" => {
                let Some(path) = action.text(&def, "path") else {
                    return Outcome::refused("no path given");
                };
                let path = match self.resolve_path(path) {
                    Ok(resolved) => resolved,
                    Err(refusal) => return Outcome::refused(refusal),
                };
                let faces = action.int(&def, "faces_per_tile").unwrap_or(8192).max(1) as usize;

                let exporter = igc_formats::igx::IgxExporter {
                    faces_per_tile: faces,
                    quantize: false,
                };
                match exporter.write_path(&self.document, &path) {
                    Ok(()) => match igc_store::IgxReader::open(&path) {
                        Ok(reader) => {
                            let manifest = reader.manifest();
                            let source: u64 = self
                                .document
                                .meshes
                                .iter()
                                .map(|m| m.num_vertices() as u64)
                                .sum();
                            let duplication = if source == 0 {
                                0.0
                            } else {
                                (manifest.total_vertices as f64 - source as f64) / source as f64
                            };
                            Outcome::ok(format!(
                                "wrote {} tile(s) to {}; {:.1}% vertex duplication at tile seams",
                                manifest.tiles.len(),
                                path.display(),
                                duplication * 100.0
                            ))
                            .with_data("tiles", Value::Int(manifest.tiles.len() as i64))
                            .with_data("duplication", Value::Float(duplication))
                        }
                        Err(e) => Outcome::failed(e.to_string()),
                    },
                    Err(e) if e.is_caller_correctable() => Outcome::refused(e.to_string()),
                    Err(e) => Outcome::failed(e.to_string()),
                }
            }

            // --------------------------------------------------------- editing
            "delete" => {
                let Some(id) = action.int(&def, "mesh").and_then(|r| self.mesh_id(r)) else {
                    return Outcome::refused("no mesh with that id");
                };
                self.checkpoint();

                self.document.meshes.retain(|m| m.id != id);
                // The nodes that referenced it must go too, or the document
                // fails its own reference check.
                let reference = GeometryRef::Mesh(id);
                let keep: Vec<usize> = (0..self.document.scene.nodes.len())
                    .filter(|i| !self.document.scene.nodes[*i].geometry.contains(&reference))
                    .collect();
                rebuild_scene(&mut self.document, &keep);

                self.document
                    .record("delete", format!("removed mesh #{}", id.raw()));
                Outcome::ok("deleted")
            }

            "clear" => {
                self.checkpoint();
                let frame = self.document.frame;
                self.document = Document::new(frame);
                self.document.record("clear", "emptied the document");
                Outcome::ok("cleared")
            }

            other => Outcome::failed(format!("unimplemented operation `{other}`")),
        }
    }

    fn check_invariant(&self, id: &str) -> Result<(), String> {
        match id {
            "indices_in_range" => {
                for mesh in &self.document.meshes {
                    let n = mesh.num_vertices() as u32;
                    if let Some(bad) = mesh.indices.iter().find(|i| **i >= n) {
                        return Err(format!(
                            "mesh `{}` has index {bad} against {n} vertices",
                            mesh.name
                        ));
                    }
                }
                Ok(())
            }
            "positions_finite" => {
                for mesh in &self.document.meshes {
                    if let Some((i, _)) = mesh
                        .positions
                        .iter()
                        .enumerate()
                        .find(|(_, p)| !p.is_finite())
                    {
                        return Err(format!("mesh `{}` vertex {i} is not finite", mesh.name));
                    }
                }
                for cloud in &self.document.clouds {
                    if cloud.positions.iter().any(|p| !p.is_finite()) {
                        return Err(format!(
                            "cloud `{}` contains a non-finite point",
                            cloud.name
                        ));
                    }
                }
                Ok(())
            }
            "attributes_sized" => {
                for mesh in &self.document.meshes {
                    mesh.attributes
                        .validate(mesh.num_vertices(), mesh.num_faces(), mesh.num_corners())
                        .map_err(|e| format!("mesh `{}`: {e}", mesh.name))?;
                }
                Ok(())
            }
            "scene_acyclic" => self.document.scene.validate().map_err(|e| e.to_string()),
            "references_resolve" => {
                for (geometry, _) in self.document.scene.flatten() {
                    let exists = match geometry {
                        GeometryRef::Mesh(id) => self.document.mesh(id).is_some(),
                        GeometryRef::PointCloud(id) => self.document.cloud(id).is_some(),
                        GeometryRef::Brep(id) => self.document.brep(id).is_some(),
                        GeometryRef::Curve(_) | GeometryRef::Surface(_) => true,
                    };
                    if !exists {
                        return Err(format!(
                            "the scene refers to {} {} which does not exist",
                            geometry.kind(),
                            geometry.id()
                        ));
                    }
                }
                Ok(())
            }
            "frame_orthogonal" => {
                if self.document.frame.is_valid() {
                    Ok(())
                } else {
                    Err("the coordinate frame names two axes the same".into())
                }
            }
            // An unknown id must fail, so that declaring an invariant and
            // forgetting to implement it breaks a test rather than passing.
            other => Err(format!("no such invariant `{other}`")),
        }
    }

    fn undo(&mut self) -> bool {
        match self.undo_stack.pop() {
            Some(previous) => {
                self.redo_stack
                    .push(std::mem::replace(&mut self.document, previous));
                true
            }
            None => false,
        }
    }

    fn redo(&mut self) -> bool {
        match self.redo_stack.pop() {
            Some(next) => {
                self.undo_stack
                    .push(std::mem::replace(&mut self.document, next));
                true
            }
            None => false,
        }
    }
}

/// Rebuild the scene keeping only the nodes named by `keep`.
///
/// Node parenthood is by index, so removing a node means renumbering every
/// reference. Rebuilding from scratch is simpler than patching the indices and
/// cannot leave a dangling one behind.
fn rebuild_scene(document: &mut Document<f64>, keep: &[usize]) {
    let old = std::mem::take(&mut document.scene);
    let mut mapping = vec![None; old.nodes.len()];

    // Walk in the original order so a parent is always re-added before its
    // children.
    for (index, _) in old.walk() {
        if !keep.contains(&index) {
            continue;
        }
        let mut node = old.nodes[index].clone();
        let parent = node.parent.and_then(|p| mapping[p]);
        node.children.clear();
        node.parent = None;
        if let Ok(new_index) = document.scene.add(node, parent) {
            mapping[index] = Some(new_index);
        }
    }
}

/// The canonical frame named by an enum parameter.
///
/// The ontology has already checked the value against the declared enum, so an
/// unrecognised string cannot arrive here through a validated action. The
/// default is still spelled out rather than left to `unreachable!`, because a
/// direct caller of `perform` is not obliged to have gone through validation
/// and a panic is a poor answer to a typo.
fn canonical_frame(name: &str) -> igc_encode::Canonical {
    match name {
        "unit_sphere" => igc_encode::Canonical::UnitSphere,
        _ => igc_encode::Canonical::UnitCube,
    }
}

/// The element type named by an enum parameter.
fn precision(name: &str) -> igc_encode::Dtype {
    match name {
        "f64" => igc_encode::Dtype::F64,
        _ => igc_encode::Dtype::F32,
    }
}

/// An engine error as the outcome an agent should see.
///
/// The distinction matters to a planner: a refusal is something to try
/// differently, a failure is something to report.
fn encoding_outcome(e: igc_core::IronError) -> Outcome {
    if e.is_caller_correctable() {
        Outcome::refused(e.to_string())
    } else {
        Outcome::failed(e.to_string())
    }
}

/// Report a written encoding.
///
/// The arrays themselves are deliberately not in here - see
/// `igc_encode::tensor` for why. What an agent gets is everything it needs to
/// hand the files to a training script and to interpret whatever comes back:
/// where they are, what shape they are, and the transform home to real units.
fn written_encoding(
    encoding: &igc_encode::Encoding,
    directory: &std::path::Path,
    what: String,
    unit: &str,
) -> Outcome {
    let manifest = &encoding.manifest;
    let shapes: Vec<String> = manifest
        .arrays
        .iter()
        .map(|a| format!("{} {:?}", a.name, a.shape))
        .collect();

    let message = format!(
        "wrote {what} to {} ({}); {}, so one canonical unit is {} {unit}; manifest.json carries \
         the transform back",
        directory.display(),
        shapes.join(", "),
        manifest.normalization.summary(),
        manifest.normalization.scale(),
    );

    Outcome::ok(message)
        .with_data("directory", Value::Text(directory.display().to_string()))
        .with_data(
            "manifest",
            Value::Text(directory.join("manifest.json").display().to_string()),
        )
        .with_data("encoding", Value::Text(manifest.encoding.clone()))
        .with_data("bytes", Value::Int(manifest.total_bytes() as i64))
        .with_data("scale", Value::Float(manifest.normalization.scale()))
        .with_data(
            "center",
            Value::Vec3(manifest.normalization.center().into()),
        )
        .with_data(
            "arrays",
            Value::List(
                manifest
                    .arrays
                    .iter()
                    .map(|a| Value::Text(format!("{}: {:?}", a.path, a.shape)))
                    .collect(),
            ),
        )
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_ontology::{Campaign, assert_conformant, assert_refuses};

    fn world_with_a_box() -> GeometryWorld {
        let mut world = GeometryWorld::new();
        let outcome = world.execute(
            &Action::new("add_primitive")
                .with("shape", Value::Text("box".into()))
                .with("size", Value::Vec3([10.0, 20.0, 30.0])),
        );
        assert!(outcome.is_ok(), "{}", outcome.message());
        world
    }

    fn mesh_id(world: &GeometryWorld) -> i64 {
        world.observe().ids(concepts::MESH)[0] as i64
    }

    #[test]
    fn the_world_conforms_to_its_own_ontology() {
        // The headline test: hundreds of generated, legal action sequences, with
        // every declared invariant re-checked after each one, every declared
        // effect verified, and undo required to restore the prior state exactly.
        let mut world = GeometryWorld::sandboxed();
        assert_conformant(
            &mut world,
            Campaign::default().with_actions(60).with_seed(20240101),
        );
    }

    #[test]
    fn conformance_holds_across_several_seeds() {
        for seed in [1u64, 7, 99, 12345] {
            let mut world = GeometryWorld::sandboxed();
            assert_conformant(
                &mut world,
                Campaign::default().with_actions(25).with_seed(seed),
            );
        }
    }

    #[test]
    fn the_encoding_operations_conform() {
        // Every other campaign runs against a sandboxed world, which omits the
        // encodings because they write files. That is right, and it would leave
        // the three newest operations with no conformance coverage at all — so
        // this one runs against a world rooted in a temporary directory.
        let dir = std::env::temp_dir().join(format!(
            "irongeometryconverter-conformance-{}-{}",
            std::process::id(),
            line!()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("a temporary directory");

        let mut world = GeometryWorld::new();
        world.working_dir = Some(dir.clone());

        assert_conformant(
            &mut world,
            Campaign::default()
                .with_actions(60)
                .with_seed(20240202)
                // Left out because their real precondition is one the type
                // language cannot express: `export` needs a path whose
                // extension names a writable format, and `import` one that
                // exists. A generated name satisfies neither, so both are
                // legitimately refused — and a refusal of an action the
                // ontology permits is what the harness reports as a defect.
                // Excluding them is honest about a gap in the schema; closing
                // it would be better, and needs a richer type than `Text`.
                .excluding(["import", "export", "tile"]),
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_primitive_is_created_and_measured() {
        let mut world = world_with_a_box();
        let id = mesh_id(&world);

        let outcome = world.execute(&Action::new("measure").with("mesh", Value::id(id as u64)));
        assert!(outcome.is_ok(), "{}", outcome.message());
        assert_eq!(
            outcome.data("volume").and_then(Value::as_f64),
            Some(10.0 * 20.0 * 30.0)
        );
        assert_eq!(
            outcome.data("area").and_then(Value::as_f64),
            Some(2.0 * (10.0 * 20.0 + 20.0 * 30.0 + 30.0 * 10.0))
        );
    }

    #[test]
    fn measuring_an_open_mesh_says_why_there_is_no_volume() {
        let mut world = GeometryWorld::new();
        world.execute(
            &Action::new("add_primitive")
                .with("shape", Value::Text("plane".into()))
                .with("size", Value::Vec3([2.0, 1.0, 2.0])),
        );
        let id = mesh_id(&world) as u64;
        let outcome = world.execute(&Action::new("measure").with("mesh", Value::id(id)));

        assert!(
            outcome.message().contains("no volume"),
            "{}",
            outcome.message()
        );
        assert!(
            outcome.message().contains("closed"),
            "{}",
            outcome.message()
        );
    }

    #[test]
    fn undo_restores_the_previous_state_exactly() {
        let mut world = world_with_a_box();
        let before = world.observe();

        let id = mesh_id(&world) as u64;
        world.execute(
            &Action::new("transform")
                .with("mesh", Value::id(id))
                .with("scale", Value::Vec3([2.0, 2.0, 2.0])),
        );
        assert!(!world.observe().same_state(&before));

        assert!(world.undo());
        assert_eq!(before.diff(&world.observe()), None);

        assert!(world.redo());
        assert!(!world.observe().same_state(&before));
    }

    #[test]
    fn a_new_edit_discards_the_redo_branch() {
        let mut world = world_with_a_box();
        world.execute(&Action::new("clear"));
        assert!(world.undo());
        assert!(world.observe().history.can_redo);

        world.execute(&Action::new("add_primitive").with("shape", Value::Text("sphere".into())));
        assert!(
            !world.observe().history.can_redo,
            "the branch must be dropped"
        );
    }

    #[test]
    fn an_unmet_precondition_is_refused_before_reaching_the_engine() {
        let mut world = GeometryWorld::new();
        let reason = assert_refuses(
            &mut world,
            &Action::new("measure").with("mesh", Value::id(1)),
        );
        assert!(reason.contains("count(mesh) >= 1"), "{reason}");
    }

    #[test]
    fn an_out_of_range_argument_is_refused_with_its_bounds() {
        let mut world = world_with_a_box();
        let reason = assert_refuses(
            &mut world,
            &Action::new("add_primitive")
                .with("shape", Value::Text("box".into()))
                .with("size", Value::Vec3([-1.0, 1.0, 1.0])),
        );
        assert!(reason.contains("> 0"), "{reason}");
    }

    #[test]
    fn an_objective_with_every_term_zeroed_is_refused_rather_than_run() {
        let mut world = world_with_a_box();
        let id = mesh_id(&world) as u64;
        let reason = assert_refuses(
            &mut world,
            &Action::new("optimize")
                .with("mesh", Value::id(id))
                .with("smoothness", Value::Float(0.0)),
        );
        assert!(reason.contains("nothing to optimise"), "{reason}");
    }

    #[test]
    fn deleting_a_mesh_leaves_the_scene_consistent() {
        let mut world = world_with_a_box();
        world.execute(&Action::new("add_primitive").with("shape", Value::Text("sphere".into())));
        let id = world.observe().ids(concepts::MESH)[0];

        let outcome = world.execute(&Action::new("delete").with("mesh", Value::id(id)));
        assert!(outcome.is_ok(), "{}", outcome.message());
        assert_eq!(world.observe().count(concepts::MESH), 1);
        // The invariant that catches a dangling scene reference.
        assert!(world.check_all_invariants().is_empty());
        world.document().validate().unwrap();
    }

    #[test]
    fn inspection_suggests_the_steps_that_would_fix_a_mesh() {
        let mut world = world_with_a_box();
        // Break the winding of one face.
        world.document_mut().meshes[0].indices.swap(0, 1);

        let id = mesh_id(&world) as u64;
        let outcome = world.execute(&Action::new("inspect_mesh").with("mesh", Value::id(id)));
        assert!(
            outcome.message().contains("inside-out"),
            "{}",
            outcome.message()
        );

        let suggestions = outcome.data("suggested_steps").unwrap();
        let names: Vec<&str> = suggestions
            .as_list()
            .unwrap()
            .iter()
            .filter_map(Value::as_text)
            .collect();
        assert!(names.contains(&"unify_winding"), "{names:?}");
    }

    #[test]
    fn a_sandboxed_world_does_not_advertise_file_operations() {
        // Listing an operation that is always refused wastes an agent's turn
        // and teaches it nothing, so the sandboxed ontology omits them.
        let sandboxed = GeometryWorld::sandboxed();
        for name in FILE_OPERATIONS {
            assert!(
                sandboxed.ontology().operation_named(name).is_none(),
                "`{name}` should not be offered by a sandboxed world"
            );
        }
        assert!(sandboxed.ontology().notes.contains_key("sandbox"));

        // And a full world does offer them.
        let full = GeometryWorld::new();
        for name in FILE_OPERATIONS {
            assert!(full.ontology().operation_named(name).is_some(), "{name}");
        }
    }

    #[test]
    fn a_sandboxed_world_still_refuses_a_file_operation_that_reaches_it() {
        // The backstop, for a caller that bypassed the ontology.
        let mut world = GeometryWorld::sandboxed();
        world.execute(&Action::new("add_primitive").with("shape", Value::Text("box".into())));

        let outcome =
            world.perform(&Action::new("export").with("path", Value::Text("x.stl".into())));
        assert!(
            outcome.message().contains("add_primitive"),
            "{}",
            outcome.message()
        );
    }

    /// `working_dir` used to be `dir.join(path)`, which reads as containment and
    /// is not: `join` discards the base outright when handed an absolute path,
    /// so an agent could name any file on the machine and be written there.
    #[test]
    fn an_absolute_path_does_not_escape_the_working_directory() {
        let mut world = world_with_a_box();
        world.working_dir = Some(PathBuf::from("/srv/models"));

        let escape = if cfg!(windows) {
            "C:\\Windows\\System32\\x.stl"
        } else {
            "/etc/x.stl"
        };
        let outcome =
            world.perform(&Action::new("export").with("path", Value::Text(escape.into())));

        assert!(
            !outcome.is_ok(),
            "an absolute path was accepted: {}",
            outcome.message()
        );
        assert!(
            outcome.message().contains("absolute"),
            "{}",
            outcome.message()
        );
    }

    /// The other half of the same hole: `join` does nothing about `..`, so a
    /// relative path could climb out of the directory it was resolved against.
    #[test]
    fn a_relative_path_cannot_climb_out_of_the_working_directory() {
        let mut world = world_with_a_box();
        world.working_dir = Some(PathBuf::from("/srv/models"));

        let outcome = world
            .perform(&Action::new("export").with("path", Value::Text("../../etc/x.stl".into())));

        assert!(
            !outcome.is_ok(),
            "a climbing path was accepted: {}",
            outcome.message()
        );
        assert!(
            outcome.message().contains("climbs"),
            "{}",
            outcome.message()
        );
    }

    /// Containment must not cost the ordinary case. `a/./b` and a plain name
    /// both resolve, and they resolve *under* the working directory.
    #[test]
    fn an_ordinary_relative_path_still_resolves_under_the_working_directory() {
        let mut world = world_with_a_box();
        world.working_dir = Some(PathBuf::from("/srv/models"));

        assert_eq!(
            world.resolve_path("out/./x.stl").unwrap(),
            PathBuf::from("/srv/models").join("out").join("x.stl")
        );
        // Climbing is fine as long as it stays inside.
        assert_eq!(
            world.resolve_path("out/../x.stl").unwrap(),
            PathBuf::from("/srv/models").join("x.stl")
        );
    }

    /// The escape hatch, for a caller that means it — a local CLI run, where
    /// the filesystem is already the user's own.
    #[test]
    fn the_boundary_can_be_opted_out_of_explicitly() {
        let mut world = world_with_a_box();
        world.working_dir = Some(PathBuf::from("/srv/models"));
        world.allow_paths_outside_working_dir = true;

        let absolute = if cfg!(windows) {
            "C:\\tmp\\x.stl"
        } else {
            "/tmp/x.stl"
        };
        assert_eq!(
            world.resolve_path(absolute).unwrap(),
            PathBuf::from(absolute)
        );
    }

    /// With no working directory there is no boundary to enforce, and a caller
    /// that set none has asked for the path it gave.
    #[test]
    fn without_a_working_directory_a_path_is_passed_through() {
        let world = world_with_a_box();
        assert!(world.working_dir.is_none());
        assert_eq!(
            world.resolve_path("out/x.stl").unwrap(),
            PathBuf::from("out/x.stl")
        );
    }

    #[test]
    fn a_frame_conversion_reports_what_it_changed() {
        let mut world = world_with_a_box();
        let outcome = world
            .execute(&Action::new("convert_frame").with("frame", Value::Text("unreal".into())));

        assert!(outcome.is_ok(), "{}", outcome.message());
        assert!(
            outcome.message().contains("centimetre"),
            "{}",
            outcome.message()
        );
        assert!(
            outcome.message().contains("winding reversed"),
            "{}",
            outcome.message()
        );
    }

    #[test]
    fn preparing_for_printing_produces_a_watertight_solid() {
        let mut world = world_with_a_box();
        world.document_mut().meshes[0].reverse_winding();

        let outcome = world
            .execute(&Action::new("prepare_for").with("target", Value::Text("printing".into())));
        assert!(outcome.is_ok(), "{}", outcome.message());
        assert_eq!(
            world.observe().fact(facts::WATERTIGHT),
            Some(Value::Bool(true))
        );
    }

    #[test]
    fn optimisation_reduces_the_objective_and_reports_how_far() {
        let mut world = GeometryWorld::new();
        world.execute(
            &Action::new("add_primitive")
                .with("shape", Value::Text("sphere".into()))
                .with("size", Value::Vec3([1.0, 1.0, 1.0]))
                .with("segments", Value::Int(16)),
        );
        // Roughen it.
        let mut state = 99u64;
        for p in &mut world.document_mut().meshes[0].positions {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            *p *= 1.0 + ((state >> 33) as f64 / (1u64 << 31) as f64 - 1.0) * 0.08;
        }

        let id = mesh_id(&world) as u64;
        let outcome = world.execute(
            &Action::new("optimize")
                .with("mesh", Value::id(id))
                .with("smoothness", Value::Float(1.0))
                .with("iterations", Value::Int(40)),
        );

        assert!(outcome.is_ok(), "{}", outcome.message());
        let before = outcome
            .data("initial_loss")
            .and_then(Value::as_f64)
            .unwrap();
        let after = outcome.data("final_loss").and_then(Value::as_f64).unwrap();
        assert!(after < before, "{}", outcome.message());
    }

    #[test]
    fn quality_is_reported_and_improved_through_the_ontology() {
        // The whole point of wiring it into the ontology: this is the path a
        // plugin or an agent takes, not the Rust API.
        let mut world = GeometryWorld::new();
        world.execute(
            &Action::new("add_primitive")
                .with("shape", Value::Text("plane".into()))
                .with("size", Value::Vec3([10.0, 1.0, 10.0]))
                .with("segments", Value::Int(10)),
        );

        // Distort the interior, leaving the outline alone.
        let mut state = 4242u64;
        let mesh = &mut world.document_mut().meshes[0];
        let bounds = mesh.bounds();
        let (lo, hi) = (bounds.min, bounds.max);
        for p in &mut mesh.positions {
            let on_edge = (p.x() - lo.x()).abs() < 1e-9
                || (p.x() - hi.x()).abs() < 1e-9
                || (p.z() - lo.z()).abs() < 1e-9
                || (p.z() - hi.z()).abs() < 1e-9;
            if on_edge {
                continue;
            }
            for axis in [0usize, 2] {
                state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
                let jitter = (state >> 33) as f64 / (1u64 << 31) as f64 - 1.0;
                p.c[axis] += jitter * 0.6;
            }
        }

        let id = mesh_id(&world) as u64;
        let report = world.execute(&Action::new("mesh_quality").with("mesh", Value::id(id)));
        assert!(report.is_ok(), "{}", report.message());
        let poor_before = report.data("poor").and_then(Value::as_f64).unwrap();
        let worst_before = report.data("worst_shape").and_then(Value::as_f64).unwrap();
        assert!(
            poor_before > 0.0,
            "the distortion must show up: {}",
            report.message()
        );
        assert_eq!(report.data("solver_ready"), Some(&Value::Bool(false)));

        let fixed = world.execute(
            &Action::new("improve_quality")
                .with("mesh", Value::id(id))
                .with("iterations", Value::Int(250)),
        );
        assert!(fixed.is_ok(), "{}", fixed.message());
        let worst_after = fixed
            .data("worst_shape_after")
            .and_then(Value::as_f64)
            .unwrap();
        assert!(
            worst_after > worst_before,
            "worst element {worst_before} -> {worst_after}"
        );

        // A second, independent report must agree with what improve_quality said.
        let again = world.execute(&Action::new("mesh_quality").with("mesh", Value::id(id)));
        let poor_after = again.data("poor").and_then(Value::as_f64).unwrap();
        assert!(poor_after < poor_before, "{}", again.message());

        // And it must be undoable, like every other mutating operation.
        assert!(world.undo());
        let restored = world.execute(&Action::new("mesh_quality").with("mesh", Value::id(id)));
        assert_eq!(
            restored.data("poor").and_then(Value::as_f64),
            Some(poor_before),
            "undo must restore the original elements"
        );
    }

    #[test]
    fn comparing_a_mesh_to_itself_answers_zero() {
        let mut world = world_with_a_box();
        world.execute(&Action::new("add_primitive").with("shape", Value::Text("sphere".into())));
        let id = mesh_id(&world) as u64;

        let outcome = world.execute(
            &Action::new("compare")
                .with("mesh", Value::id(id))
                .with("reference", Value::id(id)),
        );

        assert!(outcome.is_ok(), "{}", outcome.message());
        assert!(
            outcome
                .data("max_deviation")
                .and_then(Value::as_f64)
                .unwrap()
                < 1e-12,
            "{}",
            outcome.message()
        );
    }

    #[test]
    fn comparing_two_different_meshes_reports_a_real_deviation() {
        let mut world = world_with_a_box();
        world.execute(
            &Action::new("add_primitive")
                .with("shape", Value::Text("sphere".into()))
                .with("size", Value::Vec3([30.0, 30.0, 30.0])),
        );
        let ids = world.observe().ids(concepts::MESH);

        let outcome = world.execute(
            &Action::new("compare")
                .with("mesh", Value::id(ids[0]))
                .with("reference", Value::id(ids[1])),
        );
        assert!(outcome.is_ok(), "{}", outcome.message());
        assert!(
            outcome
                .data("max_deviation")
                .and_then(Value::as_f64)
                .unwrap()
                > 1.0
        );
    }

    #[test]
    fn every_declared_invariant_is_implemented() {
        // Catches the case where an invariant is declared and never wired up,
        // which would otherwise pass silently for ever.
        let world = world_with_a_box();
        for invariant in &world.ontology().invariants {
            world.check_invariant(&invariant.id).unwrap_or_else(|e| {
                panic!("`{}` is not satisfied on a clean world: {e}", invariant.id)
            });
        }
        assert!(world.check_invariant("invented_invariant").is_err());
    }

    #[test]
    fn a_broken_mesh_trips_the_matching_invariant() {
        let mut world = world_with_a_box();
        world.document_mut().meshes[0].indices[0] = 9999;
        let violations = world.check_all_invariants();
        assert!(
            violations.iter().any(|v| v.id == "indices_in_range"),
            "{violations:?}"
        );
    }

    #[test]
    fn history_reports_what_was_done() {
        let mut world = world_with_a_box();
        world.execute(&Action::new("convert_frame").with("frame", Value::Text("gltf".into())));

        let outcome = world.execute(&Action::new("history"));
        assert!(
            outcome.message().contains("add_primitive"),
            "{}",
            outcome.message()
        );
        assert!(
            outcome.message().contains("convert_frame"),
            "{}",
            outcome.message()
        );
    }
}

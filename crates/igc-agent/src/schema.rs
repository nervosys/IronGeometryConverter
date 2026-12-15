//! IronGeometryConverter's own ontology.
//!
//! This is the single source of truth for what an agent can do with the engine.
//! The CLI, the C ABI, the JSON-RPC server and every plugin construct actions
//! against *this* declaration — there is no second list of commands anywhere,
//! which is what stops the agent interface from drifting behind the rest.

use igc_formats::Format;
use igc_formats::postprocess::Step;
use igc_ontology::{
    Cmp, Concept, Effect, InvariantDef, Ontology, OperationDef, ParamDef, Predicate, Range, Term,
    Value, ValueType,
};

/// Concept ids, as constants so nothing depends on a spelling.
pub mod concepts {
    pub const MESH: &str = "mesh";
    pub const POINT_CLOUD: &str = "point_cloud";
    pub const BREP: &str = "brep";
    pub const MATERIAL: &str = "material";
    pub const NODE: &str = "node";
}

/// Fact names the world reports about itself.
pub mod facts {
    /// The document's declared length unit.
    pub const UNIT: &str = "document.unit";
    /// Which axis is up.
    pub const UP_AXIS: &str = "document.up_axis";
    /// Total vertices across all geometry.
    pub const VERTICES: &str = "document.vertices";
    /// Total faces.
    pub const FACES: &str = "document.faces";
    /// The bounding diagonal, the model's characteristic size.
    pub const SIZE: &str = "document.size";
    /// Whether every mesh is closed, manifold and consistently wound.
    pub const WATERTIGHT: &str = "document.watertight";
}

/// The operations that touch the filesystem.
///
/// Named here so a world without file access can omit them from its ontology
/// rather than advertising operations it will always refuse. That distinction
/// matters: an agent reads the ontology to decide what to attempt, and an
/// operation that is listed but never permitted wastes its turn and teaches it
/// nothing.
/// The largest grid a caller may ask the ontology for, per axis.
///
/// Lower than [`igc_encode::MAX_GRID_CELLS`] allows, and deliberately: the
/// ontology's job is to state a bound an agent can plan against, and 256 cubed
/// is 16.7 million values, already a 64 MB array. A caller that genuinely wants
/// more can reach the crate directly.
const MAX_GRID_RESOLUTION: f64 = 256.0;

const CANONICAL_FRAMES: [&str; 2] = ["unit_cube", "unit_sphere"];

const CANONICAL_FRAME_HELP: &str = "which canonical volume to fit the model into before encoding, so that the same shape in \
     different units encodes identically. `unit_cube` fills the grid and wastes no resolution; \
     `unit_sphere` is unchanged by rotation, which is what a rotation-equivariant model needs.";

const PRECISIONS: [&str; 2] = ["f32", "f64"];

const PRECISION_HELP: &str = "the element type of the written arrays. `f32` is what models train in and halves the size \
     of a dataset; `f64` is for checking an encoding against an analytic value.";

/// Operations that touch the filesystem.
///
/// The encodings are here because they write their arrays out - see
/// `igc_encode::tensor` for why a tensor does not travel through the JSON
/// result - so a world with no filesystem cannot offer them, and must not say
/// that it does.
pub const FILE_OPERATIONS: &[&str] = &[
    "import",
    "export",
    "tile",
    "sample_surface",
    "distance_field",
    "occupancy_field",
];

/// The engine's ontology, without the operations that touch the filesystem.
pub fn sandboxed_ontology() -> Ontology {
    let mut ontology = ontology();
    ontology
        .operations
        .retain(|o| !FILE_OPERATIONS.contains(&o.id.as_str()));
    ontology.notes.insert(
        "sandbox".into(),
        "This world has no filesystem access, so `import`, `export`, `tile` and the encoding \
         operations (`sample_surface`, `distance_field`, `occupancy_field`) are not \
         offered, because each of them writes files. Build geometry with `add_primitive` \
         instead."
            .into(),
    );
    ontology
}

/// The engine's ontology.
pub fn ontology() -> Ontology {
    let formats_in: Vec<&str> = Format::ALL.iter().map(|f| f.name()).collect();
    let steps: Vec<&str> = Step::ALL.iter().map(|s| s.name()).collect();
    let frames = [
        "gltf",
        "blender",
        "unreal",
        "unity",
        "isaac_sim",
        "cad_mm",
        "unitless_z_up",
    ];

    Ontology::new(
        "irongeometryconverter",
        env!("CARGO_PKG_VERSION"),
        "A differentiable 3D geometry engine: reads and writes eleven interchange formats, \
         repairs and measures meshes, tiles models too large to hold in memory, and optimises \
         shapes by gradient descent.",
    )
    // ---------------------------------------------------------------- concepts
    .concept(
        Concept::new(concepts::MESH, "a polygonal surface, of triangles or n-gons")
            .with("name", ValueType::Text, "what it is called")
            .with("vertices", ValueType::Int(Range::NON_NEGATIVE), "vertex count")
            .with("faces", ValueType::Int(Range::NON_NEGATIVE), "face count")
            .with(
                "watertight",
                ValueType::Bool,
                "closed, manifold and consistently wound, so it encloses a volume",
            )
            .with(
                "volume",
                ValueType::Float(Range::ANY),
                "enclosed volume; zero when the mesh is not closed",
            )
            .with("area", ValueType::Float(Range::NON_NEGATIVE), "surface area"),
    )
    .concept(
        Concept::new(concepts::POINT_CLOUD, "an unordered set of measured points")
            .with("name", ValueType::Text, "what it is called")
            .with("points", ValueType::Int(Range::NON_NEGATIVE), "how many points"),
    )
    .concept(
        Concept::new(
            concepts::BREP,
            "an exact boundary-representation solid, as read from STEP",
        )
        .with("name", ValueType::Text, "what it is called")
        .with("faces", ValueType::Int(Range::NON_NEGATIVE), "face count")
        .with(
            "analytic_faces",
            ValueType::Int(Range::NON_NEGATIVE),
            "faces on a closed-form surface rather than a spline",
        ),
    )
    .concept(
        Concept::new(concepts::MATERIAL, "a physically-based surface appearance")
            .with("name", ValueType::Text, "what it is called"),
    )
    .concept(
        Concept::new(concepts::NODE, "a placement of geometry in the scene")
            .with("name", ValueType::Text, "what it is called"),
    )
    // ------------------------------------------------------------------- facts
    .fact(facts::UNIT, ValueType::Text, "the document's length unit; `unitless` means the source file declared none")
    .fact(facts::UP_AXIS, ValueType::Text, "which axis is up")
    .fact(facts::VERTICES, ValueType::Int(Range::NON_NEGATIVE), "total vertices")
    .fact(facts::FACES, ValueType::Int(Range::NON_NEGATIVE), "total faces")
    .fact(facts::SIZE, ValueType::Float(Range::NON_NEGATIVE), "bounding diagonal, in document units")
    .fact(facts::WATERTIGHT, ValueType::Bool, "whether every mesh encloses a volume")
    // -------------------------------------------------------------- inspection
    .operation(
        OperationDef::new(
            "describe",
            "Summarise the document: what it holds, its units, and whether the geometry is sound.",
        )
        .returns("counts, units and a one-line topology verdict"),
    )
    .operation(
        OperationDef::new(
            "inspect_mesh",
            "Report one mesh's topology: whether it is closed, manifold and consistently wound, \
             how many bodies it contains, and its genus.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .returns("a structural report, and the repair steps that would fix any defects"),
    )
    .operation(
        OperationDef::new(
            "measure",
            "Measure a mesh: surface area, enclosed volume, centroid and bounding box.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .returns("area, volume, centroid and bounds"),
    )
    .operation(
        OperationDef::new(
            "formats",
            "List the formats this build can read and write, and what each is able to carry.",
        )
        .returns("a capability table"),
    )
    // ------------------------------------------------------------------- input
    .operation(
        OperationDef::new(
            "import",
            "Read a file into the document. The format is detected from the contents, not the \
             extension. Existing geometry is replaced.",
        )
        .param(ParamDef::new("path", ValueType::Text, "the file to read"))
        .param(
            ParamDef::new(
                "assume_frame",
                ValueType::enumeration(frames),
                "the convention to assume for a format that declares none, such as STL; ignored for a file that states its own units, which are authoritative",
            )
            // Optional with no default: omitting it means "let the file
            // decide". Any default here would be a convention silently imposed
            // on files that already declare their own.
            .optional_absent(),
        )
        .mutating(true)
        .returns("what was read, and in which format"),
    )
    .operation(
        OperationDef::new(
            "add_primitive",
            "Create a parametric solid at the origin.",
        )
        .param(ParamDef::new(
            "shape",
            ValueType::enumeration(["box", "sphere", "cylinder", "cone", "torus", "plane"]),
            "which primitive",
        ))
        .param(
            ParamDef::new(
                "size",
                ValueType::Vec3 {
                    component: Range::POSITIVE,
                },
                "overall dimensions; for a sphere only the first component is used as the radius",
            )
            .optional(Value::Vec3([1.0, 1.0, 1.0])),
        )
        .param(
            ParamDef::new(
                "segments",
                ValueType::Int(Range::closed(3.0, 128.0)),
                "tessellation density for curved shapes; a primitive is a starting shape, so                  this is bounded well below what a scan would have — use `subdivide` for more",
            )
            .optional(Value::Int(32)),
        )
        .effect(Effect::creates(concepts::MESH, 1))
        .effect(Effect::creates(concepts::NODE, 1))
        .mutating(true)
        .returns("the id of the new mesh"),
    )
    // ------------------------------------------------------------------ output
    .operation(
        OperationDef::new(
            "export",
            "Write the document to a file. The format follows the extension. Ask `formats` first \
             if you are unsure what the target can carry.",
        )
        .param(ParamDef::new("path", ValueType::Text, "where to write"))
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .returns("the format written, and anything the conversion lost"),
    )
    .operation(
        OperationDef::new(
            "convert_frame",
            "Re-express the document in another program's coordinate convention, converting \
             units and handedness together. Applied to the scene, so vertex buffers are untouched.",
        )
        .param(ParamDef::new(
            "frame",
            ValueType::enumeration(frames),
            "the target convention",
        ))
        .mutating(true)
        .returns("what changed, including whether winding was reversed"),
    )
    // ------------------------------------------------------------------ repair
    .operation(
        OperationDef::new(
            "postprocess",
            "Run named adaptation steps over every mesh. Steps are reordered into a working \
             sequence automatically, and each reports what it changed.",
        )
        .param(ParamDef::new(
            "steps",
            ValueType::list(
                ValueType::enumeration(steps.clone()),
                igc_ontology::list_len(1, Step::ALL.len()),
            ),
            "which steps to run",
        ))
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true)
        .returns("what each step did"),
    )
    .operation(
        OperationDef::new(
            "prepare_for",
            "Apply the standard pipeline for a destination: `rendering`, `printing`, \
             `simulation`, or `faithful` to change nothing but check soundness.",
        )
        .param(ParamDef::new(
            "target",
            ValueType::enumeration(["rendering", "printing", "simulation", "faithful"]),
            "what the geometry is for",
        ))
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true)
        .returns("what the pipeline changed"),
    )
    .operation(
        OperationDef::new(
            "transform",
            "Move, rotate and scale a mesh's vertices.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(
            ParamDef::new("translate", ValueType::vec3(), "how far to move it")
                .optional(Value::Vec3([0.0, 0.0, 0.0])),
        )
        .param(
            ParamDef::new(
                "scale",
                ValueType::Vec3 {
                    component: Range::POSITIVE,
                },
                "how much to scale each axis",
            )
            .optional(Value::Vec3([1.0, 1.0, 1.0])),
        )
        .param(
            ParamDef::new(
                "rotate_axis",
                ValueType::vec3(),
                "the axis to rotate about",
            )
            .optional(Value::Vec3([0.0, 0.0, 1.0])),
        )
        .param(
            ParamDef::new(
                "rotate_degrees",
                ValueType::Float(Range::closed(-3600.0, 3600.0)),
                "how far to rotate, in degrees",
            )
            .optional(Value::Float(0.0)),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true),
    )
    // ---------------------------------------------------------------- geometry
    .operation(
        OperationDef::new(
            "smooth",
            "Smooth a mesh. Taubin smoothing denoises without the shrinkage that plain Laplacian \
             smoothing causes, which matters for anything with tolerances.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(
            ParamDef::new(
                "iterations",
                ValueType::Int(Range::closed(1.0, 50.0)),
                "how many passes",
            )
            .optional(Value::Int(5)),
        )
        .param(
            ParamDef::new(
                "method",
                ValueType::enumeration(["taubin", "laplacian", "cotangent"]),
                "which weighting; taubin preserves volume",
            )
            .optional(Value::Text("taubin".into())),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true)
        .returns("how much the surface energy fell"),
    )
    .operation(
        OperationDef::new(
            "optimize",
            "Reshape a mesh by gradient descent on a weighted objective. This is the engine's \
             differentiable core: every term is an ordinary geometric quantity, differentiated \
             automatically rather than by a hand-written gradient.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(
            ParamDef::new(
                "smoothness",
                ValueType::Float(Range::NON_NEGATIVE),
                "weight on surface smoothness",
            )
            .optional(Value::Float(1.0)),
        )
        .param(
            ParamDef::new(
                "even_edges",
                ValueType::Float(Range::NON_NEGATIVE),
                "weight on uniform triangle size",
            )
            .optional(Value::Float(0.0)),
        )
        .param(
            ParamDef::new(
                "hold_volume",
                ValueType::Float(Range::NON_NEGATIVE),
                "weight on preserving the starting volume; stops a fitting term from shrinking the model. Every weight here is scale-free: the terms measure fractional error, so the same number means the same thing whether the part is in micrometres or metres. As a feel, 1 holds the volume to about 2%, 10 to 0.2%, and 50 to 0.1% while still allowing real smoothing",
            )
            .optional(Value::Float(0.0)),
        )
        .param(
            ParamDef::new(
                "iterations",
                ValueType::Int(Range::closed(1.0, 500.0)),
                "how many optimiser steps",
            )
            .optional(Value::Int(100)),
        )
        .param(
            ParamDef::new(
                "pin_boundary",
                ValueType::Bool,
                "hold open edges fixed, so a surface does not retreat from its own boundary",
            )
            .optional(Value::Bool(true)),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true)
        .returns("the loss before and after, and why the run stopped"),
    )
    .operation(
        OperationDef::new(
            "mass_properties",
            "Report the mass, centre of mass and inertia tensor of a closed mesh. This is what a \
             rigid-body engine or an FEA solver needs; a bounding box or a convex hull is not a \
             substitute for a part with a hole in it.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(
            ParamDef::new(
                "density",
                ValueType::Float(Range::POSITIVE),
                "mass per cubic document unit; 1.0 reports the volume as the mass",
            )
            .optional(Value::Float(1.0)),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        // Declared, not merely enforced. The implementation refuses an open
        // mesh — an open surface encloses no solid to have a mass — and a
        // precondition that lives only in the code is one an agent has to
        // discover by being refused. It is stated on the whole document rather
        // than per mesh because that is what the fact language can express, and
        // it is the sufficient condition.
        .requires(Predicate::new(
            Term::fact(facts::WATERTIGHT),
            Cmp::Eq,
            Term::constant(1.0),
        ))
        .returns("mass, centre of mass, the inertia tensor about it, and the principal axes"),
    )
    .operation(
        OperationDef::new(
            "mesh_quality",
            "Report element quality: how close each triangle is to equilateral, and how many are too distorted for a solver to use. A mesh can be watertight, manifold and correctly wound and still make an FEA or CFD solve diverge, because what those solvers need is well shaped elements. That is invisible in a topology report and invisible by looking at the model, so it has to be measured.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(
            ParamDef::new(
                "threshold",
                ValueType::Float(Range::closed(0.0, 1.0)),
                "the shape quality below which an element counts as poor; 0.3 is a common starting point, but the right value depends on the solver and the physics",
            )
            .optional(Value::Float(igc_ops::quality::DEFAULT_THRESHOLD)),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        // Deliberately no watertight precondition: element quality is defined
        // for any surface, and an open shell being measured before it is closed
        // is a normal thing to want.
        .returns("the worst and mean element quality, the angle range, and how many elements are poor"),
    )
    .operation(
        OperationDef::new(
            "improve_quality",
            "Move vertices to make elements better shaped, without changing the topology or the boundary. Use this when `mesh_quality` reports poor elements but the shape itself is right. It cannot fix a mesh that is too coarse to represent its own features — that needs subdivision or remeshing, not smoothing.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(
            ParamDef::new(
                "iterations",
                ValueType::Int(Range::closed(1.0, 5000.0)),
                "how long to work at it",
            )
            .optional(Value::Int(100)),
        )
        .param(
            ParamDef::new(
                "smoothness",
                ValueType::Float(Range::closed(0.0, 100.0)),
                "how much to weigh staying smooth against equalising elements; without it the surface can grow lumps that happen to make good triangles",
            )
            .optional(Value::Float(0.05)),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true)
        .returns("element quality before and after"),
    )

    // ------------------------------------------------- encodings for models
    //
    // Three operations rather than one `encode` with a `kind` parameter, and
    // the ontology is the reason. `distance_field` needs a closed surface and
    // `sample_surface` does not. A combined operation could not declare that:
    // stating the watertight precondition would refuse surface sampling on an
    // open shell, which is a perfectly reasonable thing to ask for, and
    // omitting it would leave the implementation refusing an action the
    // ontology permits -- the one failure the conformance harness treats as a
    // defect in itself. Preconditions that differ have to be different
    // operations.
    .operation(
        OperationDef::new(
            "sample_surface",
            "Draw points from a mesh's surface as arrays a machine-learning model can train on, \
             area-weighted so that density follows the shape rather than the tessellation. Use \
             this to turn a part into a fixed-size point cloud with normals. The draw is seeded, \
             so the same request always gives the same points, and the arrays are written as \
             .npy files with a manifest rather than returned inline - a hundred thousand \
             coordinates are for the model behind you, not for you to read.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(ParamDef::new(
            "directory",
            ValueType::Text,
            "where to write the arrays and the manifest; created if it does not exist",
        ))
        .param(
            ParamDef::new(
                "count",
                ValueType::Int(Range::closed(1.0, igc_encode::MAX_SAMPLES as f64)),
                "how many points to draw; you get exactly this many",
            )
            // Callers may ask for millions; a conformance campaign must not.
            .sampling_range(Range::closed(1.0, 512.0)),
        )
        .param(
            ParamDef::new(
                "seed",
                ValueType::Int(Range::NON_NEGATIVE),
                "which draw to take; change it for a different sample of the same surface, keep \
                 it to reproduce one exactly",
            )
            .optional(Value::Int(0)),
        )
        .param(
            ParamDef::new("frame", ValueType::enumeration(CANONICAL_FRAMES), CANONICAL_FRAME_HELP)
                .optional(Value::Text("unit_cube".into())),
        )
        .param(
            ParamDef::new("precision", ValueType::enumeration(PRECISIONS), PRECISION_HELP)
                .optional(Value::Text("f32".into())),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        // No watertight precondition, deliberately: a surface is a surface
        // whether or not it closes, and scanned input usually does not.
        .returns(
            "where the arrays were written, their shapes, and the transform that returns a \
             prediction to the model's own units",
        ),
    )
    .operation(
        OperationDef::new(
            "distance_field",
            "Sample the signed distance to a mesh on a regular grid and write it as an array a \
             model can train on: negative inside, positive outside, zero on the surface. This is \
             the representation most generative 3D models learn, because it is smooth, it is \
             defined everywhere, and a level set of it is a surface. Needs a closed mesh, since \
             'inside' is otherwise undefined - use `sample_surface` for an open shell.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(ParamDef::new(
            "directory",
            ValueType::Text,
            "where to write the array and the manifest; created if it does not exist",
        ))
        .param(
            ParamDef::new(
                "resolution",
                ValueType::Int(Range::closed(1.0, MAX_GRID_RESOLUTION)),
                "cells per axis; the array holds this cubed values, so 64 is 262144 and 128 is \
                 eight times that",
            )
            .optional(Value::Int(64))
            // The declared bound is what a caller may ask for. This is what a
            // generated action may ask for, because the campaign has to finish:
            // the cost is cubic, and 128 cells per axis is minutes of work.
            .sampling_range(Range::closed(1.0, 12.0)),
        )
        .param(
            ParamDef::new(
                "margin",
                ValueType::Float(Range::closed(0.0, 10.0)),
                "how far past the model the grid reaches, as a fraction of its size; a little \
                 margin keeps a band of outside-the-surface distance in the encoding, which a \
                 model learning a level set needs",
            )
            .optional(Value::Float(0.1)),
        )
        .param(
            ParamDef::new("frame", ValueType::enumeration(CANONICAL_FRAMES), CANONICAL_FRAME_HELP)
                .optional(Value::Text("unit_cube".into())),
        )
        .param(
            ParamDef::new("precision", ValueType::enumeration(PRECISIONS), PRECISION_HELP)
                .optional(Value::Text("f32".into())),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        // Declared rather than only enforced, for the same reason
        // `mass_properties` declares it: a precondition that lives only in the
        // code is one an agent can only discover by being refused.
        .requires(Predicate::new(
            Term::fact(facts::WATERTIGHT),
            Cmp::Eq,
            Term::constant(1.0),
        ))
        .returns(
            "where the array was written, its shape and layout, and the transform back to the \
             model's own units",
        ),
    )
    .operation(
        OperationDef::new(
            "occupancy_field",
            "Sample a mesh as a solid/empty voxel grid and write it as an array. Use this for a \
             voxel model; prefer `distance_field` for anything being optimised, because \
             occupancy is a step function - a vertex can move a long way without changing a \
             single cell - so no gradient flows back through it.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(ParamDef::new(
            "directory",
            ValueType::Text,
            "where to write the array and the manifest; created if it does not exist",
        ))
        .param(
            ParamDef::new(
                "resolution",
                ValueType::Int(Range::closed(1.0, MAX_GRID_RESOLUTION)),
                "cells per axis; the array holds this cubed values",
            )
            .optional(Value::Int(64))
            .sampling_range(Range::closed(1.0, 12.0)),
        )
        .param(
            ParamDef::new(
                "margin",
                ValueType::Float(Range::closed(0.0, 10.0)),
                "how far past the model the grid reaches, as a fraction of its size; zero makes \
                 the grid exactly enclose it",
            )
            .optional(Value::Float(0.0)),
        )
        .param(
            ParamDef::new("frame", ValueType::enumeration(CANONICAL_FRAMES), CANONICAL_FRAME_HELP)
                .optional(Value::Text("unit_cube".into())),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .requires(Predicate::new(
            Term::fact(facts::WATERTIGHT),
            Cmp::Eq,
            Term::constant(1.0),
        ))
        .returns(
            "where the array was written, its shape and layout, and how much of the grid is solid",
        ),
    )
    .operation(
        OperationDef::new(
            "decimate",
            "Reduce a mesh's face count. `quadric` collapses the edges that move the surface \
             least and keeps sharp features; `cluster` snaps vertices to a grid, which is cruder \
             but needs no connectivity and is what level-of-detail pyramids are built with.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(ParamDef::new(
            "target_faces",
            ValueType::Int(Range::closed(1.0, 100_000_000.0)),
            "roughly how many faces to keep",
        ))
        .param(
            ParamDef::new(
                "method",
                ValueType::enumeration(["quadric", "cluster"]),
                "which algorithm; quadric is better, cluster is faster",
            )
            .optional(Value::Text("quadric".into())),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true)
        .returns("the face count before and after, and how far the surface moved"),
    )
    .operation(
        OperationDef::new(
            "subdivide",
            "Refine a mesh by Loop subdivision: every triangle becomes four and the surface \
             smooths toward its limit. Open boundaries are held in place, so an open surface does \
             not retreat from its own outline.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
        .param(
            ParamDef::new(
                "levels",
                ValueType::Int(Range::closed(1.0, 3.0)),
                "how many times; each level multiplies the face count by four, and a result                  above four million faces is refused",
            )
            .optional(Value::Int(1)),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .mutating(true)
        .returns("the face count before and after"),
    )
    .operation(
        OperationDef::new(
            "compare",
            "Measure how far one mesh is from another: the mean squared distance and the worst \
             single deviation. The worst case is what a tolerance check needs.",
        )
        .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "the mesh to measure"))
        .param(ParamDef::new(
            "reference",
            ValueType::id(concepts::MESH),
            "what to measure it against",
        ))
        .requires(Predicate::at_least(concepts::MESH, 2.0))
        .returns("mean and maximum deviation, in document units"),
    )
    // ----------------------------------------------------------------- storage
    .operation(
        OperationDef::new(
            "tile",
            "Split the document into independently loadable tiles and write them as an `.igx` \
             archive, so a model too large to hold can be read a region at a time.",
        )
        .param(ParamDef::new("path", ValueType::Text, "where to write the archive"))
        .param(
            ParamDef::new(
                "faces_per_tile",
                ValueType::Int(Range::closed(16.0, 1_000_000.0)),
                "how many faces each tile holds; smaller tiles fetch less but duplicate more",
            )
            .optional(Value::Int(8192)),
        )
        .requires(Predicate::at_least(concepts::MESH, 1.0))
        .returns("how many tiles were written, and how much vertex duplication that cost"),
    )
    // ------------------------------------------------------------------ editing
    .operation(
        OperationDef::new("delete", "Remove a mesh and the nodes that place it.")
            .param(ParamDef::new("mesh", ValueType::id(concepts::MESH), "which mesh"))
            .requires(Predicate::at_least(concepts::MESH, 1.0))
            .effect(Effect::destroys(concepts::MESH, 1))
            .mutating(true),
    )
    .operation(
        OperationDef::new(
            "clear",
            "Empty the document, keeping its coordinate frame.",
        )
        .mutating(true),
    )
    .operation(
        OperationDef::new(
            "history",
            "Report what has been done to this document, in order. Every operation that changed \
             anything is on the record, including unit conversions.",
        )
        .returns("the provenance chain"),
    )
    // -------------------------------------------------------------- invariants
    .invariant(InvariantDef::new(
        "indices_in_range",
        "every face index refers to a vertex that exists",
    ))
    .invariant(InvariantDef::new(
        "positions_finite",
        "no coordinate is NaN or infinite",
    ))
    .invariant(InvariantDef::new(
        "attributes_sized",
        "every attribute buffer matches the element count of its domain",
    ))
    .invariant(InvariantDef::new(
        "scene_acyclic",
        "the scene graph is a forest, so every node has one well-defined world transform",
    ))
    .invariant(InvariantDef::new(
        "references_resolve",
        "every geometry reference from the scene names something that exists",
    ))
    .invariant(InvariantDef::new(
        "frame_orthogonal",
        "the document's coordinate frame names three mutually perpendicular axes",
    ))
    // ------------------------------------------------------------------- notes
    .note(
        "units",
        "Every length is in the document's own unit, reported as `document.unit`. A unit of \
         `unitless` means the source file declared none — STL and raw point clouds are the \
         common cases — and no conversion will be applied on a guess.",
    )
    .note(
        "conventions",
        "Programs disagree about which axis is up, how long a unit is, and whether the \
         coordinate system is right- or left-handed. `convert_frame` handles all three together, \
         including reversing triangle winding when handedness changes. Converting twice is the \
         usual way a model ends up mirrored.",
    )
    .note(
        "repair_order",
        "Repair steps depend on each other: welding must precede degenerate removal, and \
         orientation needs a closed mesh. `postprocess` reorders whatever you ask for into a \
         working sequence, so the order you list them in does not matter.",
    )
    .note(
        "lossy_conversions",
        "Most conversions succeed while discarding the point of the model. Exporting a STEP \
         solid to STL produces triangles and loses every analytic surface, unit and part name. \
         `export` reports what was lost; `formats` says in advance what a target can carry.",
    )
    .note(
        "formats",
        format!("readable and writable in this build: {}", formats_in.join(", ")),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_engines_ontology_is_internally_consistent() {
        // The check that keeps the schema honest: every concept a parameter
        // refers to, every fact a precondition reads, and every effect's target
        // must be declared.
        ontology()
            .validate()
            .unwrap_or_else(|problems| panic!("{}", problems.join("\n")));
    }

    #[test]
    fn every_operation_is_described_and_typed() {
        for operation in &ontology().operations {
            assert!(
                operation.description.len() > 20,
                "`{}` needs a description an agent can act on",
                operation.id
            );
            for param in &operation.params {
                assert!(
                    !param.description.is_empty(),
                    "`{}.{}` has no description",
                    operation.id,
                    param.name
                );
            }
        }
    }

    #[test]
    fn mutating_operations_are_marked_and_read_only_ones_return_something() {
        for operation in &ontology().operations {
            if !operation.mutates {
                assert!(
                    operation.returns.is_some(),
                    "read-only `{}` returns nothing, so calling it would be pointless",
                    operation.id
                );
            }
        }
    }

    #[test]
    fn the_format_enumeration_matches_what_the_build_supports() {
        // A drifted enumeration would let an agent ask for a format that does
        // not exist, or never learn about one that does.
        let registry = igc_formats::Registry::with_builtins();
        let ontology = ontology();
        let note = &ontology.notes["formats"];
        for format in igc_formats::Format::ALL {
            assert!(note.contains(format.name()), "{} is missing", format.name());
            assert!(registry.can_read(*format) || registry.can_write(*format));
        }
    }

    #[test]
    fn the_postprocess_step_enumeration_matches_the_pipeline() {
        let ontology = ontology();
        let operation = ontology.operation_named("postprocess").unwrap();
        let ValueType::List { item, .. } = &operation.params[0].ty else {
            panic!("steps should be a list");
        };
        let ValueType::Enum { values } = item.as_ref() else {
            panic!("steps should be an enumeration");
        };
        assert_eq!(values.len(), Step::ALL.len());
        for step in Step::ALL {
            assert!(values.contains(&step.name().to_string()), "{}", step.name());
        }
    }

    #[test]
    fn the_notes_cover_the_traps_an_agent_will_otherwise_fall_into() {
        let ontology = ontology();
        for key in ["units", "conventions", "repair_order", "lossy_conversions"] {
            assert!(ontology.notes.contains_key(key), "missing note `{key}`");
        }
    }

    #[test]
    fn the_ontology_projects_to_a_usable_tool_list() {
        let document = igc_ontology::discovery(&ontology());
        let tools = document["tools"].as_array().unwrap();

        assert!(tools.len() >= 15, "only {} tools", tools.len());
        for tool in tools {
            assert!(tool["name"].is_string());
            assert!(tool["description"].as_str().unwrap().len() > 20);
            assert_eq!(tool["inputSchema"]["type"], "object");
        }
    }
}

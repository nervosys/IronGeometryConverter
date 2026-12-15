//! What happens to geometry *after* it is parsed.
//!
//! The three reader targets all leave `postprocess.rs` at 0% coverage, because
//! no post-processing step is enabled by a default `ImportContext` — so nothing
//! that merely reads a file ever calls any of it. That is a real hole rather
//! than a quirk of the harness: every plugin runs a pipeline over what it
//! imports, `for_rendering` and `for_printing` are the two that matter most,
//! and the geometry going in is whatever was in the file.
//!
//! The attacker-controlled part is still the bytes. A pipeline is chosen by the
//! caller, not by the file — so this target varies the steps to reach the code,
//! and leaves the *geometry* those steps operate on coming from arbitrary
//! input. Degenerate faces, zero-area triangles, repeated corners, NaN
//! positions and meshes with no faces at all are the interesting inputs here,
//! and they arrive the way they would in the field: through a parser.
//!
//! Two things this deliberately does not assert:
//!
//! - **that the pipeline succeeds.** `Validate` is a step whose whole job is to
//!   fail on a bad document, so an `Err` is frequently the correct answer.
//! - **that the geometry is unchanged.** Welding vertices and dropping
//!   degenerates are supposed to change it.
//!
//! Only failing to return is a finding: a panic, an abort, or a hang.

#![no_main]

use arbitrary::Arbitrary;
use igc_core::CoordinateFrame;
use igc_formats::postprocess::{Pipeline, Step};
use igc_formats::{ImportContext, Registry};
use libfuzzer_sys::fuzz_target;

/// Mirrors `Step`, so that `igc-formats` does not take an `arbitrary`
/// dependency for fuzzing alone. No wildcard arm: a step added to `Step`
/// without a line here stops this compiling rather than going unfuzzed.
#[derive(Arbitrary, Debug, Clone, Copy)]
enum StepChoice {
    Validate,
    WeldVertices,
    RemoveDegenerates,
    RemoveUnusedVertices,
    Triangulate,
    UnifyWinding,
    OrientOutward,
    FlipWinding,
    GenerateVertexNormals,
    GenerateFaceNormals,
    FlipTextureV,
    PreTransformVertices,
    SplitComponents,
    OptimizeVertexOrder,
    DropAttributes,
}

impl From<StepChoice> for Step {
    fn from(choice: StepChoice) -> Self {
        match choice {
            StepChoice::Validate => Step::Validate,
            StepChoice::WeldVertices => Step::WeldVertices,
            StepChoice::RemoveDegenerates => Step::RemoveDegenerates,
            StepChoice::RemoveUnusedVertices => Step::RemoveUnusedVertices,
            StepChoice::Triangulate => Step::Triangulate,
            StepChoice::UnifyWinding => Step::UnifyWinding,
            StepChoice::OrientOutward => Step::OrientOutward,
            StepChoice::FlipWinding => Step::FlipWinding,
            StepChoice::GenerateVertexNormals => Step::GenerateVertexNormals,
            StepChoice::GenerateFaceNormals => Step::GenerateFaceNormals,
            StepChoice::FlipTextureV => Step::FlipTextureV,
            StepChoice::PreTransformVertices => Step::PreTransformVertices,
            StepChoice::SplitComponents => Step::SplitComponents,
            StepChoice::OptimizeVertexOrder => Step::OptimizeVertexOrder,
            StepChoice::DropAttributes => Step::DropAttributes,
        }
    }
}

/// A frame conversion runs before every step, and it is unit arithmetic on
/// numbers that came out of a file, so it belongs in the same target.
#[derive(Arbitrary, Debug, Clone, Copy)]
enum FrameChoice {
    Gltf,
    Blender,
    Unreal,
    Unity,
    IsaacSim,
    CadMm,
    UnitlessZUp,
}

impl From<FrameChoice> for CoordinateFrame {
    fn from(choice: FrameChoice) -> Self {
        match choice {
            FrameChoice::Gltf => CoordinateFrame::GLTF,
            FrameChoice::Blender => CoordinateFrame::BLENDER,
            FrameChoice::Unreal => CoordinateFrame::UNREAL,
            FrameChoice::Unity => CoordinateFrame::UNITY,
            FrameChoice::IsaacSim => CoordinateFrame::ISAAC_SIM,
            FrameChoice::CadMm => CoordinateFrame::CAD_MM,
            FrameChoice::UnitlessZUp => CoordinateFrame::UNITLESS_Z_UP,
        }
    }
}

/// The extension matters here for the same reason it does in `read_named`: a
/// format with no signature is unreachable without one, and a document that
/// never parses never reaches the pipeline at all.
#[derive(Arbitrary, Debug, Clone, Copy)]
enum Extension {
    Stl,
    Obj,
    Ply,
    Off,
    Gltf,
    Glb,
    Xyz,
    Pcd,
    Dxf,
    Step,
    Usda,
    Igx,
    Empty,
}

impl Extension {
    fn file_name(self) -> &'static str {
        match self {
            Extension::Stl => "input.stl",
            Extension::Obj => "input.obj",
            Extension::Ply => "input.ply",
            Extension::Off => "input.off",
            Extension::Gltf => "input.gltf",
            Extension::Glb => "input.glb",
            Extension::Xyz => "input.xyz",
            Extension::Pcd => "input.pcd",
            Extension::Dxf => "input.dxf",
            Extension::Step => "input.step",
            Extension::Usda => "input.usda",
            Extension::Igx => "input.igx",
            Extension::Empty => "input",
        }
    }
}

fuzz_target!(
    |input: (Extension, Vec<StepChoice>, Option<FrameChoice>, &[u8])| {
        let (extension, steps, frame, data) = input;

        // A pipeline of thousands of steps measures how long a loop takes, not
        // whether the steps are correct, and libFuzzer would report the timeout as
        // a hang. The interesting interactions are between a handful of steps.
        if steps.len() > 16 {
            return;
        }

        let registry = Registry::with_builtins();
        let context = ImportContext {
            file_name: Some(extension.file_name().to_string()),
            name: Some("input".to_string()),
            ..ImportContext::default()
        };

        // Most inputs will not parse. That is fine and expected — the reader
        // targets cover the parsers, and this one only cares about what happens
        // once a document exists.
        let Ok((mut document, _)) = registry.read(data, &context) else {
            return;
        };

        let mut pipeline = Pipeline::new(steps.into_iter().map(Step::from));
        if let Some(frame) = frame {
            pipeline = pipeline.into_frame(frame.into());
        }

        let _ = pipeline.apply(&mut document);
    }
);

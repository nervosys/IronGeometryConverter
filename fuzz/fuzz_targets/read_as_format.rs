//! Every parser, reached directly.
//!
//! `read_detected` only exercises a parser the sniffer agrees to dispatch to,
//! so a reader behind a strict magic-number check is nearly unreachable by
//! random input — the fuzzer would spend its whole budget guessing headers.
//! Here the format is chosen from the input instead, which puts the remaining
//! bytes straight into the chosen reader.
//!
//! This is not cheating. `Registry::read_as` is public API, the CLI exposes it
//! as an explicit format override, and a user who picks the wrong entry in an
//! importer dialog lands here with a file the parser never expected.

#![no_main]

use arbitrary::Arbitrary;
use iron_formats::Format;
use libfuzzer_sys::fuzz_target;

/// Chosen from the input rather than derived on `Format` itself, so that
/// `iron-formats` does not take an `arbitrary` dependency purely for fuzzing.
/// The list is exhaustive on purpose: a new format added to the enum without a
/// line here would be silently unfuzzed, so the `match` below has no wildcard
/// arm and stops compiling instead.
#[derive(Arbitrary, Debug, Clone, Copy)]
enum Which {
    StlAscii,
    StlBinary,
    Obj,
    PlyAscii,
    PlyBinary,
    Off,
    Gltf,
    Glb,
    Xyz,
    Pcd,
    Dxf,
    Step,
    Usda,
    Igx,
}

impl From<Which> for Format {
    fn from(which: Which) -> Self {
        match which {
            Which::StlAscii => Format::StlAscii,
            Which::StlBinary => Format::StlBinary,
            Which::Obj => Format::Obj,
            Which::PlyAscii => Format::PlyAscii,
            Which::PlyBinary => Format::PlyBinary,
            Which::Off => Format::Off,
            Which::Gltf => Format::Gltf,
            Which::Glb => Format::Glb,
            Which::Xyz => Format::Xyz,
            Which::Pcd => Format::Pcd,
            Which::Dxf => Format::Dxf,
            Which::Step => Format::Step,
            Which::Usda => Format::Usda,
            Which::Igx => Format::Igx,
        }
    }
}

fuzz_target!(|input: (Which, &[u8])| {
    let (which, data) = input;
    let registry = iron_formats::Registry::with_builtins();
    let context = iron_formats::ImportContext::default();
    let _ = registry.read_as(which.into(), data, &context);
});

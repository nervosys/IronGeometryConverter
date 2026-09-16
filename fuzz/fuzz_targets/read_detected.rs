//! The door an attacker actually walks through.
//!
//! `Registry::read` is what the CLI, the MCP server, the C ABI and every plugin
//! call when a user opens a file: it sniffs the format from the bytes and
//! dispatches. This target feeds it arbitrary input and asserts only that it
//! *returns* — an `Err` is a perfectly good outcome, and the whole point is
//! that a malformed file must produce one rather than take the process down.
//!
//! What counts as a failure here:
//!
//! - a panic, which crosses the C ABI as an unwind that `catch_unwind` in
//!   `iron-ffi` can catch, but which still kills a Rust host;
//! - an abort, which nothing can catch — this is how the allocation bombs in
//!   `847d376` killed FreeCAD and Unreal, and `overflow-checks` is on in this
//!   profile so a wrapping size computation trips here rather than silently
//!   producing a bad bound;
//! - a hang, which libFuzzer reports on its own timeout.

#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let registry = iron_formats::Registry::with_builtins();
    let context = iron_formats::ImportContext::default();
    // The result is deliberately ignored. Refusing a file is correct behaviour,
    // so there is nothing to assert about *which* answer comes back — only that
    // one does.
    let _ = registry.read(data, &context);
});

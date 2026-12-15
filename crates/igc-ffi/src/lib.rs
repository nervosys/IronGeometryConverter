//! # igc-ffi
//!
//! The C ABI: one door, through which every host drives the engine.
//!
//! ## Why the surface is this small
//!
//! A conventional C binding exposes one function per operation. With forty
//! operations that is forty signatures to declare, forty to bind in Python,
//! forty to marshal in C#, and forty to keep in step every time the engine
//! changes — six times over, once per plugin. In practice they do not stay in
//! step, and the plugins quietly become subsets of the engine.
//!
//! So this surface is five functions, and the interesting one is
//! [`iron_call`]: it takes the same JSON request the RPC server takes and
//! returns the same JSON response. Adding an operation to the ontology makes it
//! callable from Blender, FreeCAD, Unreal and Isaac Sim with no binding work at
//! all, because none of them binds operations — they bind *one* function.
//!
//! ## Memory
//!
//! Every string this library returns is heap-allocated by Rust and must be
//! released with [`iron_string_free`]. Freeing it with the host's `free` is
//! undefined behaviour: on Windows the two allocators are genuinely different
//! heaps, and the crash appears somewhere unrelated much later.
//!
//! ## Panics
//!
//! Unwinding across an FFI boundary is undefined behaviour, so every entry
//! point catches panics and converts them into a JSON error. A bug in the engine
//! becomes a message the host can report rather than a process that vanishes.

use igc_agent::{GeometryWorld, World};
use serde_json::{Value as Json, json};
use std::ffi::{CStr, CString, c_char};
use std::panic::{AssertUnwindSafe, catch_unwind};

/// An opaque handle to a live document.
pub struct IronWorld {
    inner: GeometryWorld,
}

/// The engine's version, as a static NUL-terminated string.
///
/// Never freed by the caller — it is a literal, not an allocation.
///
/// # Safety
/// The returned pointer is valid for the lifetime of the process.
#[unsafe(no_mangle)]
pub extern "C" fn iron_version() -> *const c_char {
    concat!(env!("CARGO_PKG_VERSION"), "\0").as_ptr() as *const c_char
}

/// Create a world with filesystem access.
///
/// # Safety
/// The returned pointer must be released with [`iron_world_free`].
#[unsafe(no_mangle)]
pub extern "C" fn iron_world_new() -> *mut IronWorld {
    Box::into_raw(Box::new(IronWorld {
        inner: GeometryWorld::new(),
    }))
}

/// Create a world that cannot touch the filesystem.
///
/// Its ontology omits the file operations, so a host embedding this in an
/// untrusted context advertises only what it will actually permit.
///
/// # Safety
/// The returned pointer must be released with [`iron_world_free`].
#[unsafe(no_mangle)]
pub extern "C" fn iron_world_new_sandboxed() -> *mut IronWorld {
    Box::into_raw(Box::new(IronWorld {
        inner: GeometryWorld::sandboxed(),
    }))
}

/// Release a world.
///
/// # Safety
/// `world` must be a pointer returned by [`iron_world_new`] or
/// [`iron_world_new_sandboxed`] that has not already been freed. A null pointer
/// is accepted and ignored.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn iron_world_free(world: *mut IronWorld) {
    if world.is_null() {
        return;
    }
    drop(unsafe { Box::from_raw(world) });
}

/// Release a string returned by this library.
///
/// # Safety
/// `text` must be a pointer this library returned and has not already been
/// freed. A null pointer is accepted and ignored.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn iron_string_free(text: *mut c_char) {
    if text.is_null() {
        return;
    }
    drop(unsafe { CString::from_raw(text) });
}

/// Perform one request and return the response as JSON.
///
/// The request is the same object the RPC server accepts:
///
/// ```json
/// {"method": "tools/call", "params": {"name": "add_primitive",
///  "arguments": {"shape": "box", "size": [10, 20, 30]}}}
/// ```
///
/// Also accepted, as a convenience for hosts that would rather not build the
/// envelope, is the bare form `{"name": ..., "arguments": {...}}`, which is
/// treated as a `tools/call`.
///
/// # Safety
/// `world` must be a valid world pointer and `request` a valid NUL-terminated
/// UTF-8 string. The returned string must be released with
/// [`iron_string_free`]; it is null only if allocation itself failed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn iron_call(world: *mut IronWorld, request: *const c_char) -> *mut c_char {
    let response = catch_unwind(AssertUnwindSafe(|| {
        let Some(world) = (unsafe { world.as_mut() }) else {
            return failure("the world pointer is null");
        };
        let Some(request) = (unsafe { read_str(request) }) else {
            return failure("the request is null or not valid UTF-8");
        };

        let parsed: Json = match serde_json::from_str(&request) {
            Ok(v) => v,
            Err(e) => return failure(&format!("malformed JSON request: {e}")),
        };

        // Accept the bare `{"name": ...}` form as a tools/call.
        let envelope = if parsed.get("method").is_some() {
            parsed
        } else if parsed.get("name").is_some() {
            json!({ "id": Json::Null, "method": "tools/call", "params": parsed })
        } else {
            return failure(
                "the request needs either a `method`, or a `name` and `arguments` to be treated as a tool call",
            );
        };

        igc_agent::handle(&mut world.inner, &envelope).to_string()
    }))
    // A panic must not unwind into C. Reporting it as an error lets the host
    // show something useful instead of the process disappearing.
    .unwrap_or_else(|_| failure("the engine panicked; this is a bug in IronGeometryConverter"));

    into_c_string(response)
}

/// The discovery document: what this world is and what it can do.
///
/// A host's first call. Equivalent to `iron_call` with `{"method":"describe"}`,
/// and provided separately because every plugin needs it and none of them should
/// have to build an envelope to get it.
///
/// Note that this is *not* MCP's `initialize`. That method negotiates a
/// protocol version and reports capabilities, which is what a protocol client
/// needs and tells a plugin nothing; this returns the engine's own discovery
/// document — concepts, operations, preconditions, effects and invariants.
///
/// # Safety
/// `world` must be a valid world pointer. The returned string must be released
/// with [`iron_string_free`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn iron_describe(world: *mut IronWorld) -> *mut c_char {
    let response = catch_unwind(AssertUnwindSafe(|| {
        let Some(world) = (unsafe { world.as_mut() }) else {
            return failure("the world pointer is null");
        };
        match serde_json::to_string(&igc_agent::discovery(World::ontology(&world.inner))) {
            Ok(text) => text,
            Err(e) => failure(&format!("encoding the ontology: {e}")),
        }
    }))
    .unwrap_or_else(|_| failure("the engine panicked while describing itself"));

    into_c_string(response)
}

/// A JSON error response, as a string.
fn failure(message: &str) -> String {
    json!({
        "jsonrpc": "2.0",
        "id": Json::Null,
        "error": { "code": -32603, "message": message },
    })
    .to_string()
}

/// Read a C string as owned UTF-8.
unsafe fn read_str(text: *const c_char) -> Option<String> {
    if text.is_null() {
        return None;
    }
    unsafe { CStr::from_ptr(text) }
        .to_str()
        .ok()
        .map(str::to_string)
}

/// Hand a string to C, or null if it cannot be represented.
fn into_c_string(text: String) -> *mut c_char {
    // A NUL byte inside the string would truncate it silently on the C side, so
    // it is replaced rather than passed through.
    let cleaned = if text.contains('\0') {
        text.replace('\0', "\u{FFFD}")
    } else {
        text
    };
    match CString::new(cleaned) {
        Ok(c) => c.into_raw(),
        Err(_) => std::ptr::null_mut(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Call through the C surface the way a host would, and parse the response.
    fn call(world: *mut IronWorld, request: &str) -> Json {
        let c_request = CString::new(request).unwrap();
        let raw = unsafe { iron_call(world, c_request.as_ptr()) };
        assert!(!raw.is_null());
        let text = unsafe { CStr::from_ptr(raw) }.to_str().unwrap().to_string();
        unsafe { iron_string_free(raw) };
        serde_json::from_str(&text).unwrap()
    }

    #[test]
    fn a_host_can_build_and_measure_geometry_through_one_function() {
        let world = iron_world_new_sandboxed();

        let created = call(
            world,
            r#"{"method":"tools/call","params":{"name":"add_primitive",
                "arguments":{"shape":"box","size":[2,2,2]}}}"#,
        );
        assert_eq!(created["result"]["status"], "ok", "{created}");

        let id = created["result"]["produced"][0].as_u64().unwrap();
        let measured = call(
            world,
            &format!(
                r#"{{"method":"tools/call","params":{{"name":"measure","arguments":{{"mesh":{id}}}}}}}"#
            ),
        );
        assert_eq!(measured["result"]["data"]["volume"], json!(8.0));

        unsafe { iron_world_free(world) };
    }

    #[test]
    fn the_bare_tool_call_form_is_accepted() {
        let world = iron_world_new_sandboxed();
        let response = call(world, r#"{"name":"describe","arguments":{}}"#);
        assert_eq!(response["result"]["status"], "ok", "{response}");
        unsafe { iron_world_free(world) };
    }

    #[test]
    fn a_null_world_is_reported_rather_than_dereferenced() {
        let request = CString::new(r#"{"method":"describe"}"#).unwrap();
        let raw = unsafe { iron_call(std::ptr::null_mut(), request.as_ptr()) };
        let text = unsafe { CStr::from_ptr(raw) }.to_str().unwrap().to_string();
        unsafe { iron_string_free(raw) };

        assert!(text.contains("null"), "{text}");
    }

    #[test]
    fn a_null_request_is_reported() {
        let world = iron_world_new_sandboxed();
        let raw = unsafe { iron_call(world, std::ptr::null()) };
        let text = unsafe { CStr::from_ptr(raw) }.to_str().unwrap().to_string();
        unsafe { iron_string_free(raw) };

        assert!(text.contains("null"), "{text}");
        unsafe { iron_world_free(world) };
    }

    #[test]
    fn malformed_json_produces_an_error_not_a_crash() {
        let world = iron_world_new_sandboxed();
        let response = call(world, "{not json");
        assert_eq!(response["error"]["code"], -32603);
        assert!(
            response["error"]["message"]
                .as_str()
                .unwrap()
                .contains("malformed")
        );
        unsafe { iron_world_free(world) };
    }

    #[test]
    fn a_request_with_neither_method_nor_name_says_what_is_missing() {
        let world = iron_world_new_sandboxed();
        let response = call(world, r#"{"arguments":{}}"#);
        let message = response["error"]["message"].as_str().unwrap();
        assert!(message.contains("method"), "{message}");
        assert!(message.contains("name"), "{message}");
        unsafe { iron_world_free(world) };
    }

    #[test]
    fn freeing_null_is_harmless() {
        // Hosts do this on an error path constantly.
        unsafe { iron_world_free(std::ptr::null_mut()) };
        unsafe { iron_string_free(std::ptr::null_mut()) };
    }

    #[test]
    fn the_version_is_readable_and_needs_no_freeing() {
        let version = unsafe { CStr::from_ptr(iron_version()) }.to_str().unwrap();
        assert_eq!(version, env!("CARGO_PKG_VERSION"));
    }

    #[test]
    fn describe_returns_the_ontology() {
        let world = iron_world_new_sandboxed();
        let raw = unsafe { iron_describe(world) };
        let text = unsafe { CStr::from_ptr(raw) }.to_str().unwrap().to_string();
        unsafe { iron_string_free(raw) };

        let document: Json = serde_json::from_str(&text).unwrap();
        assert_eq!(document["name"], "irongeometryconverter");
        assert!(document["tools"].as_array().unwrap().len() > 10);
        assert!(document["notes"]["units"].is_string());
        unsafe { iron_world_free(world) };
    }

    #[test]
    fn a_sandboxed_world_does_not_offer_file_operations_through_the_abi() {
        let world = iron_world_new_sandboxed();
        let response = call(world, r#"{"method":"tools/list"}"#);
        let tools = response["result"]["tools"].as_array().unwrap();
        assert!(!tools.iter().any(|t| t["name"] == "import"));
        unsafe { iron_world_free(world) };
    }

    #[test]
    fn two_worlds_are_independent() {
        let a = iron_world_new_sandboxed();
        let b = iron_world_new_sandboxed();

        call(a, r#"{"name":"add_primitive","arguments":{"shape":"box"}}"#);
        let described = call(b, r#"{"name":"describe","arguments":{}}"#);

        assert_eq!(described["result"]["data"]["meshes"], json!(0));
        unsafe { iron_world_free(a) };
        unsafe { iron_world_free(b) };
    }
}

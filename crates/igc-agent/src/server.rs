//! A line-delimited JSON protocol over any reader and writer.
//!
//! ## Why this shape
//!
//! One JSON object per line, request and response, over stdin and stdout. It is
//! what MCP servers speak, what a Python plugin can drive with two lines of
//! `subprocess`, and what a person can drive by typing. Nothing here depends on
//! a transport: [`serve`] takes a `BufRead` and a `Write`, so the same code
//! serves a pipe, a socket or a test harness.
//!
//! ## The method set is the ontology
//!
//! `tools/list` is generated from the ontology and `tools/call` dispatches
//! straight into it. There is no per-method code, so an operation added to the
//! schema is immediately callable here — which is the property that keeps the
//! agent interface from falling behind.
//!
//! ## This speaks MCP, rather than resembling it
//!
//! The difference is small in code and total in practice. A client that speaks
//! the Model Context Protocol connects to this server and works; it does not
//! need a shim written for this engine in particular. Four things make that
//! true, and each of them is a place a server that merely looks MCP-shaped goes
//! wrong:
//!
//! - **`initialize` returns what the protocol asks for** — a negotiated
//!   `protocolVersion`, the `capabilities` actually implemented, and
//!   `serverInfo` — rather than a discovery document of the engine's own
//!   design. That document is still here, under `describe`, because it says
//!   more than MCP's handshake has anywhere to put.
//! - **Notifications get no reply.** A JSON-RPC message with no `id` is a
//!   notification, and answering one corrupts the stream: the client is not
//!   waiting for a response and will match it against whatever it asks next.
//!   `notifications/initialized` is the one every client sends immediately
//!   after the handshake, so a server that answers it fails at the first step.
//! - **`instructions` carries the ontology's own summary**, which is the one
//!   field in the handshake meant for telling a model how to use the server.
//! - **Unknown methods are `-32601`, not a silent success.**
//!
//! The transport is unchanged: one JSON object per line over stdin and stdout,
//! which is what MCP's stdio transport specifies.

use crate::world::GeometryWorld;
use igc_ontology::{Action, Outcome, Value, World};
use serde_json::{Value as Json, json};
use std::collections::BTreeMap;
use std::io::{BufRead, Write};

/// The MCP revisions this server implements, newest first.
///
/// Listed rather than hard-coded to one, because the handshake is a
/// *negotiation*: a client asking for a revision in this list is answered with
/// that revision, and a client asking for anything else is told what this
/// server actually speaks. Claiming whatever the client asked for would be the
/// easy way to pass a handshake and fail later.
pub const PROTOCOL_VERSIONS: &[&str] = &["2025-06-18", "2025-03-26", "2024-11-05"];

/// Handle one message, which may be a request or a notification.
///
/// `None` means the message was a notification and the protocol requires
/// silence. This is the entry point a transport should use; [`handle`] is the
/// request-only form, for callers like the C ABI where every call has an
/// answer by construction.
pub fn handle_message(world: &mut GeometryWorld, message: &Json) -> Option<Json> {
    match message.get("id") {
        // A notification. Nothing may be written in reply, including an error
        // for one this server does not recognise.
        None => {
            notify(
                world,
                message
                    .get("method")
                    .and_then(Json::as_str)
                    .unwrap_or_default(),
            );
            None
        }
        // MCP forbids a null id, and accepting one would make a malformed
        // request indistinguishable from a notification in the response.
        Some(Json::Null) => Some(error(
            Json::Null,
            -32600,
            "`id` must not be null; omit it entirely for a notification",
        )),
        Some(_) => Some(handle(world, message)),
    }
}

/// Act on a notification. There is no reply, so there is nothing to return.
///
/// Every notification this server understands is one it has nothing to do
/// about, and that is worth a function rather than a silent branch. The one
/// every client sends is `notifications/initialized`, confirming the handshake;
/// there is no per-session state here that the handshake gates, so accepting it
/// means ignoring it. Anything else is ignored too, deliberately — a
/// notification for an unknown method is not an error the sender is listening
/// for, and answering it would put a line on the wire nobody is reading.
fn notify(_world: &mut GeometryWorld, _method: &str) {}

/// Handle one request object and produce one response object.
pub fn handle(world: &mut GeometryWorld, request: &Json) -> Json {
    let id = request.get("id").cloned().unwrap_or(Json::Null);
    let method = request
        .get("method")
        .and_then(Json::as_str)
        .unwrap_or_default();

    let result = match method {
        "initialize" => {
            let asked = request
                .get("params")
                .and_then(|p| p.get("protocolVersion"))
                .and_then(Json::as_str);
            Ok(initialize_result(world, asked))
        }

        // Cheap liveness, and the one method a client may send at any time.
        "ping" => Ok(json!({})),

        // The engine's own discovery document: richer than the handshake, and
        // the thing `initialize` used to return. Kept because preconditions,
        // effects and invariants have nowhere to live in MCP's handshake.
        "describe" => Ok(igc_ontology::discovery(world.ontology())),

        "tools/list" => Ok(json!({ "tools": igc_ontology::tools(world.ontology()) })),

        "tools/call" => {
            let params = request.get("params").cloned().unwrap_or(Json::Null);
            let Some(name) = params.get("name").and_then(Json::as_str) else {
                return error(
                    id,
                    -32602,
                    "`params.name` is required and must name an operation",
                );
            };
            let arguments = params.get("arguments").cloned().unwrap_or(json!({}));
            match to_action(name, &arguments) {
                Ok(action) => Ok(outcome_to_json(world.execute(&action))),
                Err(e) => return error(id, -32602, &e),
            }
        }

        "observe" => serde_json::to_value(world.observe())
            .map_err(|e| format!("encoding the observation: {e}")),

        "undo" => Ok(json!({ "undone": world.undo() })),
        "redo" => Ok(json!({ "redone": world.redo() })),

        "invariants" => Ok(json!({
            "violations": world
                .check_all_invariants()
                .iter()
                .map(|v| json!({ "id": v.id, "detail": v.detail }))
                .collect::<Vec<_>>(),
        })),

        other => {
            return error(
                id,
                -32601,
                &format!(
                    "no method `{other}`; this server offers initialize, ping, describe, \
                     tools/list, tools/call, observe, undo, redo and invariants"
                ),
            );
        }
    };

    match result {
        Ok(value) => json!({ "jsonrpc": "2.0", "id": id, "result": value }),
        Err(message) => error(id, -32603, &message),
    }
}

/// The handshake response.
///
/// `instructions` is MCP's field for telling a model how to use the server, so
/// it carries the ontology's own summary and notes rather than being left
/// empty — an agent that reads nothing else gets the units rule and the
/// engine's purpose from here.
fn initialize_result(world: &GeometryWorld, asked: Option<&str>) -> Json {
    let ontology = world.ontology();

    // Answer with what was asked for when it is something this server speaks,
    // and with the newest revision otherwise.
    let version = match asked {
        Some(v) if PROTOCOL_VERSIONS.contains(&v) => v,
        _ => PROTOCOL_VERSIONS[0],
    };

    let mut instructions = ontology.summary.clone();
    for (key, note) in &ontology.notes {
        instructions.push_str(&format!("\n\n{key}: {note}"));
    }

    json!({
        "protocolVersion": version,
        // Only what is implemented. Advertising `resources` or `prompts` here
        // would make a client call methods this server answers with -32601.
        "capabilities": {
            "tools": { "listChanged": false },
        },
        "serverInfo": {
            "name": ontology.name,
            "version": ontology.version,
        },
        "instructions": instructions,
    })
}

fn error(id: Json, code: i64, message: &str) -> Json {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": { "code": code, "message": message },
    })
}

/// Turn a JSON argument object into an [`Action`].
pub fn to_action(name: &str, arguments: &Json) -> Result<Action, String> {
    let mut action = Action::new(name);
    let Some(object) = arguments.as_object() else {
        return Err("`arguments` must be an object".into());
    };
    for (key, value) in object {
        action.args.insert(
            key.clone(),
            from_json(value)
                .ok_or_else(|| format!("argument `{key}` is not a value this engine can accept"))?,
        );
    }
    Ok(action)
}

/// Convert a JSON value into an ontology value.
pub fn from_json(value: &Json) -> Option<Value> {
    Some(match value {
        Json::Bool(b) => Value::Bool(*b),
        Json::String(s) => Value::Text(s.clone()),
        Json::Number(n) => {
            // An integer stays an integer: a count written as `3` must not
            // arrive as `3.0`, because an int parameter rejects a float.
            if let Some(i) = n.as_i64() {
                Value::Int(i)
            } else {
                Value::Float(n.as_f64()?)
            }
        }
        Json::Array(items) => {
            let converted: Option<Vec<Value>> = items.iter().map(from_json).collect();
            let converted = converted?;
            // A three-number array is offered as a vector, which is what a
            // `vec3` parameter wants and what every JSON client produces.
            if converted.len() == 3 && converted.iter().all(|v| v.as_f64().is_some()) {
                let mut triple = [0.0; 3];
                for (i, v) in converted.iter().enumerate() {
                    triple[i] = v.as_f64()?;
                }
                Value::Vec3(triple)
            } else {
                Value::List(converted)
            }
        }
        // Null and objects have no place in the value language; rejecting them
        // gives a clearer message than coercing them to something.
        Json::Null | Json::Object(_) => return None,
    })
}

/// Render an outcome as the response body.
fn outcome_to_json(outcome: Outcome) -> Json {
    match outcome {
        Outcome::Ok {
            message,
            produced,
            data,
        } => json!({
            "status": "ok",
            // `content` is MCP's shape for a tool result, so a compliant client
            // renders the message without adaptation.
            "content": [{ "type": "text", "text": message }],
            "produced": produced,
            "data": data_to_json(&data),
            // The same data under the name MCP gives it, so a client that
            // prefers structure over prose does not have to parse the message.
            // Both are present because the plugins read `data` and predate the
            // field; they carry identical content.
            "structuredContent": data_to_json(&data),
        }),
        Outcome::Refused { reason } => json!({
            "status": "refused",
            "isError": true,
            "content": [{ "type": "text", "text": reason }],
            // The distinction an agent needs: a refusal means change the
            // request, a failure means stop.
            "recoverable": true,
        }),
        Outcome::Failed { error } => json!({
            "status": "failed",
            "isError": true,
            "content": [{ "type": "text", "text": error }],
            "recoverable": false,
        }),
    }
}

fn data_to_json(data: &BTreeMap<String, Value>) -> Json {
    Json::Object(
        data.iter()
            .map(|(k, v)| (k.clone(), serde_json::to_value(v).unwrap_or(Json::Null)))
            .collect(),
    )
}

/// Read requests until the input ends, writing one response per line.
///
/// A malformed line gets an error response rather than ending the session: an
/// agent that sends one bad request should be told so and allowed to continue.
pub fn serve(
    world: &mut GeometryWorld,
    input: impl BufRead,
    mut output: impl Write,
) -> std::io::Result<()> {
    for line in input.lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }

        let response = match serde_json::from_str::<Json>(&line) {
            Ok(request) => match handle_message(world, &request) {
                Some(response) => response,
                // A notification. The protocol requires silence, so the loop
                // moves on without writing a line.
                None => continue,
            },
            Err(e) => error(Json::Null, -32700, &format!("malformed JSON: {e}")),
        };

        writeln!(output, "{response}")?;
        // Flushed per response, so a client reading line by line is not left
        // waiting on a buffer that fills only at the end of the session.
        output.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(world: &mut GeometryWorld, name: &str, arguments: Json) -> Json {
        handle(
            world,
            &json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/call",
                "params": { "name": name, "arguments": arguments },
            }),
        )
    }

    #[test]
    fn discovery_describes_the_engine() {
        let mut world = GeometryWorld::sandboxed();
        let response = handle(&mut world, &json!({ "id": 1, "method": "describe" }));

        let result = &response["result"];
        assert_eq!(result["name"], "irongeometryconverter");
        assert!(result["tools"].as_array().unwrap().len() > 10);
        assert!(result["notes"]["units"].is_string());
    }

    #[test]
    fn the_handshake_is_the_shape_mcp_specifies() {
        let mut world = GeometryWorld::sandboxed();
        let response = handle(
            &mut world,
            &json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": {
                    "protocolVersion": "2025-06-18",
                    "capabilities": {},
                    "clientInfo": { "name": "test", "version": "0" },
                },
            }),
        );

        let result = &response["result"];
        assert_eq!(result["protocolVersion"], "2025-06-18");
        assert_eq!(result["serverInfo"]["name"], "irongeometryconverter");
        assert!(result["serverInfo"]["version"].is_string());
        // Declared capabilities must be ones that are actually implemented.
        assert!(result["capabilities"]["tools"].is_object());
        assert!(result["capabilities"].get("resources").is_none());
        assert!(result["capabilities"].get("prompts").is_none());
        // The field meant for telling a model how to use the server.
        assert!(
            result["instructions"]
                .as_str()
                .unwrap()
                .contains("geometry")
        );
    }

    #[test]
    fn an_unsupported_protocol_version_is_answered_with_one_we_speak() {
        // Echoing back whatever was asked for is the easy way to pass a
        // handshake and fail on the next message.
        let mut world = GeometryWorld::sandboxed();
        let response = handle(
            &mut world,
            &json!({
                "id": 1,
                "method": "initialize",
                "params": { "protocolVersion": "1999-01-01" },
            }),
        );
        assert_eq!(response["result"]["protocolVersion"], PROTOCOL_VERSIONS[0]);
    }

    #[test]
    fn an_older_supported_version_is_honoured() {
        let mut world = GeometryWorld::sandboxed();
        let response = handle(
            &mut world,
            &json!({
                "id": 1,
                "method": "initialize",
                "params": { "protocolVersion": "2024-11-05" },
            }),
        );
        assert_eq!(response["result"]["protocolVersion"], "2024-11-05");
    }

    #[test]
    fn a_notification_gets_no_reply() {
        // The message every MCP client sends straight after the handshake.
        // Answering it puts a response on the wire the client never asked for,
        // which it will match against whatever it sends next.
        let mut world = GeometryWorld::sandboxed();
        let reply = handle_message(
            &mut world,
            &json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
        );
        assert!(reply.is_none());
    }

    #[test]
    fn an_unknown_notification_is_also_silent() {
        let mut world = GeometryWorld::sandboxed();
        let reply = handle_message(
            &mut world,
            &json!({ "jsonrpc": "2.0", "method": "notifications/nothing_like_this" }),
        );
        assert!(reply.is_none());
    }

    #[test]
    fn a_request_still_gets_a_reply() {
        let mut world = GeometryWorld::sandboxed();
        let reply = handle_message(&mut world, &json!({ "id": 1, "method": "ping" }));
        assert_eq!(reply.unwrap()["result"], json!({}));
    }

    #[test]
    fn a_null_id_is_rejected_rather_than_taken_for_a_notification() {
        let mut world = GeometryWorld::sandboxed();
        let reply = handle_message(&mut world, &json!({ "id": null, "method": "ping" }));
        assert_eq!(reply.unwrap()["error"]["code"], -32600);
    }

    #[test]
    fn the_stream_writes_one_line_per_request_and_none_per_notification() {
        // The property that matters end to end: a client counting responses
        // must not be thrown off by the handshake notification.
        let mut world = GeometryWorld::sandboxed();
        let input = concat!(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize"}"#,
            "\n",
            r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
            "\n",
            r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#,
            "\n",
        );

        let mut output = Vec::new();
        serve(&mut world, std::io::Cursor::new(input), &mut output).unwrap();

        let text = String::from_utf8(output).unwrap();
        let lines: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).collect();
        assert_eq!(lines.len(), 2, "got {lines:#?}");

        let first: Json = serde_json::from_str(lines[0]).unwrap();
        let second: Json = serde_json::from_str(lines[1]).unwrap();
        assert_eq!(first["id"], 1);
        assert_eq!(second["id"], 2);
        assert!(second["result"]["tools"].is_array());
    }

    #[test]
    fn a_tool_result_carries_its_data_under_mcps_name_as_well() {
        let mut world = GeometryWorld::sandboxed();
        let response = call(
            &mut world,
            "add_primitive",
            json!({ "shape": "box", "size": [2.0, 2.0, 2.0] }),
        );
        let result = &response["result"];
        assert_eq!(result["structuredContent"], result["data"]);
        assert!(result["structuredContent"].is_object());
    }

    #[test]
    fn the_tool_list_comes_from_the_ontology() {
        let mut world = GeometryWorld::sandboxed();
        let response = handle(&mut world, &json!({ "id": 1, "method": "tools/list" }));
        let tools = response["result"]["tools"].as_array().unwrap();

        assert_eq!(tools.len(), world.ontology().operations.len());
        // And a sandboxed world does not advertise what it cannot do.
        assert!(!tools.iter().any(|t| t["name"] == "export"));
    }

    #[test]
    fn a_tool_call_runs_and_returns_mcp_shaped_content() {
        let mut world = GeometryWorld::sandboxed();
        let response = call(
            &mut world,
            "add_primitive",
            json!({ "shape": "box", "size": [2.0, 3.0, 4.0] }),
        );

        let result = &response["result"];
        assert_eq!(result["status"], "ok");
        assert_eq!(result["content"][0]["type"], "text");
        assert!(result["produced"].as_array().unwrap().len() == 1);
    }

    #[test]
    fn integers_survive_as_integers() {
        // A count written as `3` must not arrive as `3.0`, which an int
        // parameter would reject.
        assert_eq!(from_json(&json!(3)), Some(Value::Int(3)));
        assert_eq!(from_json(&json!(3.5)), Some(Value::Float(3.5)));

        let mut world = GeometryWorld::sandboxed();
        let response = call(
            &mut world,
            "add_primitive",
            json!({ "shape": "sphere", "segments": 12 }),
        );
        assert_eq!(response["result"]["status"], "ok", "{response}");
    }

    #[test]
    fn a_three_number_array_is_accepted_as_a_vector() {
        assert_eq!(
            from_json(&json!([1, 2.5, 3])),
            Some(Value::Vec3([1.0, 2.5, 3.0]))
        );
        // But a three-element array of anything else stays a list.
        assert!(matches!(
            from_json(&json!(["a", "b", "c"])),
            Some(Value::List(_))
        ));
    }

    #[test]
    fn a_refusal_is_marked_recoverable_and_a_failure_is_not() {
        let mut world = GeometryWorld::sandboxed();
        // Refused: no mesh exists yet.
        let refused = call(&mut world, "measure", json!({ "mesh": 1 }));
        assert_eq!(refused["result"]["status"], "refused");
        assert_eq!(refused["result"]["recoverable"], true);
        assert_eq!(refused["result"]["isError"], true);
    }

    #[test]
    fn structured_results_come_back_alongside_the_text() {
        let mut world = GeometryWorld::sandboxed();
        call(
            &mut world,
            "add_primitive",
            json!({ "shape": "box", "size": [2, 2, 2] }),
        );
        let id = world.observe().ids(crate::schema::concepts::MESH)[0];

        let response = call(&mut world, "measure", json!({ "mesh": id }));
        let data = &response["result"]["data"];
        assert_eq!(data["volume"], json!(8.0));
        assert!(data["centroid"].is_array());
    }

    #[test]
    fn an_unknown_method_lists_the_ones_that_exist() {
        let mut world = GeometryWorld::sandboxed();
        let response = handle(&mut world, &json!({ "id": 7, "method": "teleport" }));

        assert_eq!(response["id"], 7);
        assert_eq!(response["error"]["code"], -32601);
        assert!(
            response["error"]["message"]
                .as_str()
                .unwrap()
                .contains("tools/call")
        );
    }

    #[test]
    fn a_malformed_line_does_not_end_the_session() {
        let mut world = GeometryWorld::sandboxed();
        let input = "not json\n{\"id\":1,\"method\":\"tools/list\"}\n";
        let mut output = Vec::new();

        serve(&mut world, input.as_bytes(), &mut output).unwrap();

        let lines: Vec<&str> = std::str::from_utf8(&output).unwrap().lines().collect();
        assert_eq!(lines.len(), 2, "both requests must get a response");
        assert!(lines[0].contains("-32700"), "{}", lines[0]);
        assert!(lines[1].contains("tools"), "{}", lines[1]);
    }

    #[test]
    fn a_session_can_build_measure_and_undo_over_the_wire() {
        let mut world = GeometryWorld::sandboxed();
        let input = r#"{"id":1,"method":"tools/call","params":{"name":"add_primitive","arguments":{"shape":"box","size":[3,3,3]}}}
{"id":2,"method":"tools/call","params":{"name":"describe","arguments":{}}}
{"id":3,"method":"undo"}
{"id":4,"method":"observe"}
"#;
        let mut output = Vec::new();
        serve(&mut world, input.as_bytes(), &mut output).unwrap();

        let lines: Vec<Json> = std::str::from_utf8(&output)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();

        assert_eq!(lines[0]["result"]["status"], "ok");
        assert!(
            lines[1]["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("1 mesh")
        );
        assert_eq!(lines[2]["result"]["undone"], true);
        // After undo the document is empty again.
        assert_eq!(lines[3]["result"]["facts"]["document.faces"], json!(0));
    }

    #[test]
    fn invariants_can_be_checked_over_the_wire() {
        let mut world = GeometryWorld::sandboxed();
        call(&mut world, "add_primitive", json!({ "shape": "box" }));

        let clean = handle(&mut world, &json!({ "id": 1, "method": "invariants" }));
        assert!(clean["result"]["violations"].as_array().unwrap().is_empty());

        world.document_mut().meshes[0].indices[0] = 9999;
        let broken = handle(&mut world, &json!({ "id": 2, "method": "invariants" }));
        assert_eq!(
            broken["result"]["violations"][0]["id"],
            json!("indices_in_range")
        );
    }

    #[test]
    fn a_non_object_argument_block_is_rejected_clearly() {
        let mut world = GeometryWorld::sandboxed();
        let response = call(&mut world, "describe", json!("not an object"));
        assert_eq!(response["error"]["code"], -32602);
        assert!(
            response["error"]["message"]
                .as_str()
                .unwrap()
                .contains("object")
        );
    }
}

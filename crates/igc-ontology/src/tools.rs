//! Publishing the ontology as tool definitions an agent runtime understands.
//!
//! ## Why this is a projection and not the source
//!
//! The ontology is richer than a tool schema: it declares preconditions,
//! effects, reversibility and invariants, none of which JSON Schema can express.
//! Generating the tool list *from* the ontology rather than maintaining it
//! separately means the two can never disagree — and the parts that do not
//! survive the projection are folded into each tool's description, where an
//! agent will actually read them.
//!
//! The result is deliberately plain JSON Schema, so it works as an MCP tool
//! list, an OpenAI function definition or an Anthropic tool definition without
//! adaptation.

use crate::schema::{Ontology, OperationDef};
use crate::value::{Range, ValueType};
use serde_json::{Map, Value as Json, json};

/// JSON Schema for one value type.
pub fn json_schema(ty: &ValueType) -> Json {
    match ty {
        ValueType::Bool => json!({ "type": "boolean" }),

        ValueType::Int(range) => {
            let mut schema = Map::new();
            schema.insert("type".into(), json!("integer"));
            add_bounds(&mut schema, range);
            Json::Object(schema)
        }

        ValueType::Float(range) => {
            let mut schema = Map::new();
            schema.insert("type".into(), json!("number"));
            add_bounds(&mut schema, range);
            Json::Object(schema)
        }

        ValueType::Text => json!({ "type": "string" }),

        ValueType::Id { concept } => json!({
            "type": "integer",
            "minimum": 0,
            "description": format!("the id of an existing {concept}"),
        }),

        ValueType::Vec3 { component } => {
            let mut item = Map::new();
            item.insert("type".into(), json!("number"));
            add_bounds(&mut item, component);
            json!({
                "type": "array",
                "items": Json::Object(item),
                "minItems": 3,
                "maxItems": 3,
                "description": "an [x, y, z] triple",
            })
        }

        ValueType::Enum { values } => json!({
            "type": "string",
            "enum": values,
        }),

        ValueType::List { item, len } => {
            let mut schema = Map::new();
            schema.insert("type".into(), json!("array"));
            schema.insert("items".into(), json_schema(item));
            if let Some(min) = len.min {
                schema.insert("minItems".into(), json!(min.max(0.0) as u64));
            }
            if let Some(max) = len.max {
                schema.insert("maxItems".into(), json!(max.max(0.0) as u64));
            }
            Json::Object(schema)
        }
    }
}

/// Add numeric bounds, respecting exclusivity.
fn add_bounds(schema: &mut Map<String, Json>, range: &Range) {
    if let Some(min) = range.min {
        let key = if range.min_exclusive {
            "exclusiveMinimum"
        } else {
            "minimum"
        };
        schema.insert(key.into(), json!(min));
    }
    if let Some(max) = range.max {
        let key = if range.max_exclusive {
            "exclusiveMaximum"
        } else {
            "maximum"
        };
        schema.insert(key.into(), json!(max));
    }
}

/// The description an agent sees for one operation.
///
/// Everything the projection would otherwise lose is appended in prose:
/// preconditions, effects, whether it mutates, whether it can be undone, and
/// what it returns. These are exactly the facts that determine whether an agent
/// should call a tool, so putting them anywhere less visible would be a mistake.
pub fn tool_description(def: &OperationDef) -> String {
    let mut out = def.description.clone();

    if !def.requires.is_empty() {
        let conditions: Vec<String> = def.requires.iter().map(|p| p.describe()).collect();
        out.push_str(&format!("\n\nRequires: {}.", conditions.join(", ")));
    }

    if !def.effects.is_empty() {
        let effects: Vec<String> = def
            .effects
            .iter()
            .map(|e| {
                if e.delta >= 0 {
                    format!("creates {} {}", e.delta, e.concept)
                } else {
                    format!("destroys {} {}", -e.delta, e.concept)
                }
            })
            .collect();
        out.push_str(&format!("\n\nEffect: {}.", effects.join(", ")));
    }

    if let Some(returns) = &def.returns {
        out.push_str(&format!("\n\nReturns: {returns}."));
    }

    out.push_str(if def.mutates {
        if def.reversible {
            "\n\nChanges state; can be undone."
        } else {
            "\n\nChanges state; cannot be undone."
        }
    } else {
        "\n\nRead-only."
    });

    out
}

/// One operation as a tool definition.
pub fn tool(def: &OperationDef) -> Json {
    let mut properties = Map::new();
    let mut required = Vec::new();

    for param in &def.params {
        let mut schema = json_schema(&param.ty);
        if let Json::Object(map) = &mut schema {
            // A parameter's own description takes precedence over any the type
            // supplied, since it says what the value means *here*.
            if !param.description.is_empty() {
                map.insert("description".into(), json!(param.description));
            }
            if let Some(default) = &param.default {
                map.insert(
                    "default".into(),
                    serde_json::to_value(default).unwrap_or(Json::Null),
                );
            }
        }
        properties.insert(param.name.clone(), schema);
        if param.is_required() {
            required.push(param.name.clone());
        }
    }

    json!({
        "name": def.id,
        "description": tool_description(def),
        "inputSchema": {
            "type": "object",
            "properties": Json::Object(properties),
            "required": required,
            // Rejecting unknown properties is what turns an agent's typo into a
            // correctable error instead of a silently ignored argument.
            "additionalProperties": false,
        },
    })
}

/// The whole ontology as a tool list.
pub fn tools(ontology: &Ontology) -> Json {
    Json::Array(ontology.operations.iter().map(tool).collect())
}

/// The ontology as a single discovery document.
///
/// What an agent should fetch first: what this system is, what it contains, what
/// it guarantees, and what it can be asked to do.
pub fn discovery(ontology: &Ontology) -> Json {
    json!({
        "name": ontology.name,
        "version": ontology.version,
        "summary": ontology.summary,
        "concepts": ontology.concepts.iter().map(|c| json!({
            "id": c.id,
            "description": c.description,
            "properties": c.properties.iter().map(|p| json!({
                "name": p.name,
                "schema": json_schema(&p.ty),
                "description": p.description,
            })).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
        "facts": ontology.facts.iter().map(|f| json!({
            "name": f.name,
            "schema": json_schema(&f.ty),
            "description": f.description,
        })).collect::<Vec<_>>(),
        "invariants": ontology.invariants.iter().map(|i| json!({
            "id": i.id,
            "description": i.description,
        })).collect::<Vec<_>>(),
        "notes": ontology.notes,
        "tools": tools(ontology),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{Concept, Effect, OperationDef, ParamDef, Predicate};
    use crate::value::Value;

    fn ontology() -> Ontology {
        Ontology::new("geometry", "1.0", "a geometry engine")
            .concept(Concept::new("mesh", "a polygonal surface"))
            .operation(
                OperationDef::new("boolean_union", "merge two meshes into one")
                    .param(ParamDef::new("a", ValueType::id("mesh"), "the first mesh"))
                    .param(ParamDef::new("b", ValueType::id("mesh"), "the second mesh"))
                    .param(
                        ParamDef::new(
                            "tolerance",
                            ValueType::Float(Range::POSITIVE),
                            "how close counts as coincident",
                        )
                        .optional(Value::Float(1e-6)),
                    )
                    .requires(Predicate::at_least("mesh", 2.0))
                    .effect(Effect::creates("mesh", 1))
                    .effect(Effect::destroys("mesh", 2))
                    .mutating(true)
                    .returns("the id of the merged mesh"),
            )
            .operation(OperationDef::new("measure", "report volume and area"))
            .note("units", "every length is in the document's declared unit")
    }

    #[test]
    fn a_tool_lists_only_its_required_parameters_as_required() {
        let ontology = ontology();
        let tool = tool(ontology.operation_named("boolean_union").unwrap());

        let required = tool["inputSchema"]["required"].as_array().unwrap();
        assert_eq!(required.len(), 2);
        assert!(required.iter().any(|v| v == "a"));
        assert!(!required.iter().any(|v| v == "tolerance"));
    }

    #[test]
    fn an_optional_parameter_carries_its_default() {
        let ontology = ontology();
        let tool = tool(ontology.operation_named("boolean_union").unwrap());
        assert_eq!(
            tool["inputSchema"]["properties"]["tolerance"]["default"],
            json!(1e-6)
        );
    }

    #[test]
    fn exclusive_bounds_survive_the_projection() {
        // `> 0` and `>= 0` are different constraints, and an agent that reads
        // the wrong one generates a degenerate solid.
        let schema = json_schema(&ValueType::Float(Range::POSITIVE));
        assert_eq!(schema["exclusiveMinimum"], json!(0.0));
        assert!(schema.get("minimum").is_none());

        let inclusive = json_schema(&ValueType::Float(Range::NON_NEGATIVE));
        assert_eq!(inclusive["minimum"], json!(0.0));
    }

    #[test]
    fn a_vector_projects_to_a_fixed_length_array() {
        let schema = json_schema(&ValueType::vec3());
        assert_eq!(schema["type"], json!("array"));
        assert_eq!(schema["minItems"], json!(3));
        assert_eq!(schema["maxItems"], json!(3));
    }

    #[test]
    fn an_enumeration_projects_to_its_values() {
        let schema = json_schema(&ValueType::enumeration(["stl", "glb"]));
        assert_eq!(schema["enum"], json!(["stl", "glb"]));
    }

    #[test]
    fn what_json_schema_cannot_say_is_written_into_the_description() {
        let ontology = ontology();
        let description = tool_description(ontology.operation_named("boolean_union").unwrap());

        assert!(description.contains("count(mesh) >= 2"), "{description}");
        assert!(description.contains("creates 1 mesh"), "{description}");
        assert!(description.contains("destroys 2 mesh"), "{description}");
        assert!(
            description.contains("the id of the merged mesh"),
            "{description}"
        );
        assert!(description.contains("can be undone"), "{description}");
    }

    #[test]
    fn a_read_only_operation_says_so() {
        let ontology = ontology();
        let description = tool_description(ontology.operation_named("measure").unwrap());
        assert!(description.contains("Read-only"), "{description}");
    }

    #[test]
    fn unknown_arguments_are_rejected_by_the_schema() {
        // So an agent's typo becomes a correctable error rather than an
        // argument that is silently ignored.
        let ontology = ontology();
        let tool = tool(ontology.operation_named("measure").unwrap());
        assert_eq!(tool["inputSchema"]["additionalProperties"], json!(false));
    }

    #[test]
    fn the_discovery_document_carries_everything_an_agent_needs() {
        let document = discovery(&ontology());

        assert_eq!(document["name"], json!("geometry"));
        assert_eq!(document["tools"].as_array().unwrap().len(), 2);
        assert_eq!(document["concepts"][0]["id"], json!("mesh"));
        assert!(
            document["notes"]["units"]
                .as_str()
                .unwrap()
                .contains("unit")
        );
        // And is valid JSON end to end.
        let text = serde_json::to_string(&document).unwrap();
        assert!(serde_json::from_str::<Json>(&text).is_ok());
    }
}

// Every unsafe block in IronGeometryConverter lives in `igc-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! `iron` — the command-line interface.
//!
//! ## Why this is thin
//!
//! Every subcommand here builds an [`Action`] and hands it to the same
//! [`GeometryWorld`] an agent drives. There is no command implemented only for
//! the CLI, and no operation the CLI can reach that an agent cannot. That is
//! what "agentic-first" is supposed to mean in practice, and the only way to
//! keep it true is to give the CLI no private path to the engine.
//!
//! The exception is `serve`, which is not an operation but a transport.

use clap::{Parser, Subcommand};
use igc_agent::{Action, GeometryWorld, Outcome, Value, World};
use std::io::{BufReader, IsTerminal};
use std::process::ExitCode;

#[derive(Parser)]
#[command(
    name = "iron",
    version,
    about = "IronGeometryConverter — a differentiable 3D geometry engine",
    long_about = "Reads and writes eleven interchange formats, repairs and measures meshes, \
                  tiles models too large to hold in memory, and optimises shapes by gradient \
                  descent.\n\n\
                  Every subcommand is an operation from the engine's ontology; `iron ontology` \
                  prints the whole list."
)]
struct Cli {
    /// Print results as JSON rather than prose.
    #[arg(long, global = true)]
    json: bool,

    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Summarise a file: what it holds, its units, and whether the geometry is sound.
    Info {
        /// The file to read.
        path: String,
        /// Also report each mesh's topology.
        #[arg(long)]
        topology: bool,
    },

    /// Convert between formats, reporting anything the conversion loses.
    Convert {
        /// The file to read.
        input: String,
        /// Where to write. The format follows the extension.
        output: String,
        /// Re-express in another program's convention: gltf, blender, unreal,
        /// unity, isaac_sim, cad_mm.
        #[arg(long)]
        frame: Option<String>,
        /// Adapt the geometry for a destination: rendering, printing, simulation.
        #[arg(long)]
        prepare: Option<String>,
        /// Assume this convention for a format that declares none, such as STL.
        #[arg(long)]
        assume: Option<String>,
    },

    /// Repair a mesh and report what changed.
    Repair {
        input: String,
        output: String,
        /// Named steps to run instead of the standard printing pipeline.
        #[arg(long, value_delimiter = ',')]
        steps: Vec<String>,
    },

    /// Measure a file's geometry.
    Measure { path: String },

    /// Report element quality, and optionally improve it.
    ///
    /// A mesh can be watertight and still be unusable by an FEA or CFD solver,
    /// because those need well shaped elements. This is what reports that.
    Quality {
        path: String,
        /// The shape quality below which an element counts as poor.
        #[arg(long, default_value_t = igc_ops::quality::DEFAULT_THRESHOLD)]
        threshold: f64,
        /// Improve the elements and write the result here.
        #[arg(long)]
        output: Option<String>,
        #[arg(long, default_value_t = 200)]
        iterations: i64,
    },

    /// Split a model into streamable tiles and write an `.igx` archive.
    Tile {
        input: String,
        output: String,
        #[arg(long, default_value_t = 8192)]
        faces_per_tile: i64,
    },

    /// Reshape a mesh by gradient descent.
    Optimize {
        input: String,
        output: String,
        #[arg(long, default_value_t = 1.0)]
        smoothness: f64,
        #[arg(long, default_value_t = 0.0)]
        even_edges: f64,
        /// Weight on preserving the starting volume.
        #[arg(long, default_value_t = 0.0)]
        hold_volume: f64,
        #[arg(long, default_value_t = 100)]
        iterations: i64,
    },

    /// List the formats this build can read and write.
    Formats,

    /// Print the engine's ontology — every operation, with its arguments,
    /// preconditions and effects.
    Ontology {
        /// Print the machine-readable discovery document instead of a listing.
        #[arg(long)]
        json: bool,
        /// Print just the tool definitions, for an agent runtime.
        #[arg(long)]
        tools: bool,
    },

    /// Run one operation by name, with JSON arguments.
    ///
    /// The general form: anything the ontology offers, whether or not it has a
    /// dedicated subcommand.
    Call {
        /// The operation to run.
        operation: String,
        /// Its arguments, as a JSON object.
        #[arg(default_value = "{}")]
        arguments: String,
        /// Read this file into the document first.
        #[arg(long)]
        input: Option<String>,
        /// Write the document here afterwards.
        #[arg(long)]
        output: Option<String>,
    },

    /// Speak the JSON protocol on stdin and stdout, for an agent runtime.
    Serve {
        /// Refuse filesystem access, and omit the file operations from the
        /// advertised ontology.
        #[arg(long)]
        sandboxed: bool,
    },
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(&cli) {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("iron: {message}");
            ExitCode::FAILURE
        }
    }
}

/// Run an action and turn a refusal or failure into an error.
///
/// The distinction the ontology draws is preserved: a refusal says what to
/// change, a failure says the engine broke. Both exit non-zero, because a script
/// needs to know either way.
fn perform(world: &mut GeometryWorld, action: Action, json: bool) -> Result<Outcome, String> {
    let outcome = world.execute(&action);
    match &outcome {
        Outcome::Ok { message, data, .. } => {
            if json {
                let body = serde_json::json!({
                    "operation": action.operation,
                    "message": message,
                    "data": data,
                });
                println!(
                    "{}",
                    serde_json::to_string_pretty(&body).unwrap_or_default()
                );
            } else if !message.is_empty() {
                println!("{message}");
            }
            Ok(outcome)
        }
        Outcome::Refused { reason } => Err(reason.clone()),
        Outcome::Failed { error } => {
            Err(format!("{error} (this is a bug in IronGeometryConverter)"))
        }
    }
}

fn import(
    world: &mut GeometryWorld,
    path: &str,
    assume: Option<&str>,
    json: bool,
) -> Result<(), String> {
    let mut action = Action::new("import").with("path", Value::Text(path.to_string()));
    if let Some(frame) = assume {
        action = action.with("assume_frame", Value::Text(frame.to_string()));
    }
    perform(world, action, json).map(|_| ())
}

fn export(world: &mut GeometryWorld, path: &str, json: bool) -> Result<(), String> {
    perform(
        world,
        Action::new("export").with("path", Value::Text(path.to_string())),
        json,
    )
    .map(|_| ())
}

/// The id of the first mesh, for subcommands that act on "the" mesh.
fn first_mesh(world: &GeometryWorld) -> Result<u64, String> {
    world
        .observe()
        .ids("mesh")
        .first()
        .copied()
        .ok_or_else(|| "the file contains no mesh geometry".to_string())
}

fn run(cli: &Cli) -> Result<(), String> {
    let json = cli.json;

    match &cli.command {
        Command::Info { path, topology } => {
            let mut world = GeometryWorld::new();
            import(&mut world, path, None, false)?;
            perform(&mut world, Action::new("describe"), json)?;

            if *topology {
                for id in world.observe().ids("mesh") {
                    perform(
                        &mut world,
                        Action::new("inspect_mesh").with("mesh", Value::id(id)),
                        json,
                    )?;
                }
            }
            Ok(())
        }

        Command::Convert {
            input,
            output,
            frame,
            prepare,
            assume,
        } => {
            let mut world = GeometryWorld::new();
            import(&mut world, input, assume.as_deref(), false)?;

            if let Some(target) = prepare {
                perform(
                    &mut world,
                    Action::new("prepare_for").with("target", Value::Text(target.clone())),
                    json,
                )?;
            }
            if let Some(frame) = frame {
                perform(
                    &mut world,
                    Action::new("convert_frame").with("frame", Value::Text(frame.clone())),
                    json,
                )?;
            }
            export(&mut world, output, json)
        }

        Command::Repair {
            input,
            output,
            steps,
        } => {
            let mut world = GeometryWorld::new();
            import(&mut world, input, None, false)?;

            if steps.is_empty() {
                perform(
                    &mut world,
                    Action::new("prepare_for").with("target", Value::Text("printing".into())),
                    json,
                )?;
            } else {
                perform(
                    &mut world,
                    Action::new("postprocess").with(
                        "steps",
                        Value::List(steps.iter().cloned().map(Value::Text).collect()),
                    ),
                    json,
                )?;
            }
            export(&mut world, output, json)
        }

        Command::Measure { path } => {
            let mut world = GeometryWorld::new();
            import(&mut world, path, None, false)?;
            let mesh = first_mesh(&world)?;
            perform(
                &mut world,
                Action::new("measure").with("mesh", Value::id(mesh)),
                json,
            )
            .map(|_| ())
        }

        Command::Quality {
            path,
            threshold,
            output,
            iterations,
        } => {
            let mut world = GeometryWorld::new();
            import(&mut world, path, None, false)?;
            let mesh = first_mesh(&world)?;

            perform(
                &mut world,
                Action::new("mesh_quality")
                    .with("mesh", Value::id(mesh))
                    .with("threshold", Value::Float(*threshold)),
                json,
            )?;

            match output {
                Some(output) => {
                    perform(
                        &mut world,
                        Action::new("improve_quality")
                            .with("mesh", Value::id(mesh))
                            .with("iterations", Value::Int(*iterations)),
                        json,
                    )?;
                    export(&mut world, output, json)
                }
                None => Ok(()),
            }
        }

        Command::Tile {
            input,
            output,
            faces_per_tile,
        } => {
            let mut world = GeometryWorld::new();
            import(&mut world, input, None, false)?;
            perform(
                &mut world,
                Action::new("tile")
                    .with("path", Value::Text(output.clone()))
                    .with("faces_per_tile", Value::Int(*faces_per_tile)),
                json,
            )
            .map(|_| ())
        }

        Command::Optimize {
            input,
            output,
            smoothness,
            even_edges,
            hold_volume,
            iterations,
        } => {
            let mut world = GeometryWorld::new();
            import(&mut world, input, None, false)?;
            let mesh = first_mesh(&world)?;

            perform(
                &mut world,
                Action::new("optimize")
                    .with("mesh", Value::id(mesh))
                    .with("smoothness", Value::Float(*smoothness))
                    .with("even_edges", Value::Float(*even_edges))
                    .with("hold_volume", Value::Float(*hold_volume))
                    .with("iterations", Value::Int(*iterations)),
                json,
            )?;
            export(&mut world, output, json)
        }

        Command::Formats => {
            let mut world = GeometryWorld::new();
            perform(&mut world, Action::new("formats"), json).map(|_| ())
        }

        Command::Ontology {
            json: as_json,
            tools,
        } => {
            let world = GeometryWorld::new();
            let ontology = World::ontology(&world);
            if *tools {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&igc_agent::tools(ontology)).unwrap_or_default()
                );
            } else if *as_json || json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&igc_agent::discovery(ontology))
                        .unwrap_or_default()
                );
            } else {
                print!("{}", ontology.listing());
            }
            Ok(())
        }

        Command::Call {
            operation,
            arguments,
            input,
            output,
        } => {
            let mut world = GeometryWorld::new();
            if let Some(path) = input {
                import(&mut world, path, None, false)?;
            }

            let parsed: serde_json::Value = serde_json::from_str(arguments)
                .map_err(|e| format!("the arguments are not valid JSON: {e}"))?;
            let action = igc_agent::server::to_action(operation, &parsed)?;

            perform(&mut world, action, json)?;
            match output {
                Some(path) => export(&mut world, path, json),
                None => Ok(()),
            }
        }

        Command::Serve { sandboxed } => {
            let mut world = if *sandboxed {
                GeometryWorld::sandboxed()
            } else {
                GeometryWorld::new()
            };

            let stdin = std::io::stdin();
            if stdin.is_terminal() {
                // Said once, to stderr, so it cannot corrupt the protocol on
                // stdout — and only when a person is evidently at the keyboard.
                eprintln!(
                    "iron serve: an MCP server, reading one JSON message per line.\n  \
                     {{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\"}}\n  \
                     {{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}}\n  \
                     {{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/list\"}}\n\
                     `describe` returns the fuller ontology, with the preconditions and \
                     effects MCP has nowhere to put."
                );
            }
            igc_agent::serve(&mut world, BufReader::new(stdin.lock()), std::io::stdout())
                .map_err(|e| e.to_string())
        }
    }
}

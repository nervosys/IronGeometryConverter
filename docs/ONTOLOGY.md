# The ontology

The machine-readable description of what the engine contains and what can be
done to it — and the source of truth every other interface is generated from.

## Why it comes first

A conventional application exposes its behaviour through a GUI, and an agent
interface is bolted on afterwards: usually a thin subset, usually drifting out of
date. Inverting that is what "agentic-first" means here. The `Action` surface is
primary; the CLI, the C ABI, the JSON-RPC server and all six plugins are clients
of it. There is no capability reachable only through a menu.

```
                    iron-agent/src/schema.rs
                  the single declaration
                            │
   ┌──────────┬─────────────┼─────────────┬──────────────┐
   │          │             │             │              │
 CLI       C ABI      JSON-RPC       plugins      conformance
                       server        (6 hosts)      harness
```

## What an operation declares

```rust
OperationDef::new("boolean_union", "merge two meshes into one")
    .param(ParamDef::new("a", ValueType::id("mesh"), "the first mesh"))
    .param(ParamDef::new("b", ValueType::id("mesh"), "the second mesh"))
    .param(ParamDef::new("tolerance", ValueType::Float(Range::POSITIVE), "...")
        .optional(Value::Float(1e-6)))
    .requires(Predicate::at_least("mesh", 2.0))
    .effect(Effect::creates("mesh", 1))
    .effect(Effect::destroys("mesh", 2))
    .mutating(true)
    .returns("the id of the merged mesh")
```

Five things beyond a signature: **preconditions** (what must be true first),
**effects** (how the object population changes), whether it **mutates**, whether
it is **reversible**, and what it **returns**.

Those are not documentation. Each one is checked.

## The payoff: testing that writes itself

Property-testing a geometry engine is normally hard because writing the oracle is
hard. The ontology moves the difficulty. Because operations declare their types,
ranges and preconditions, a generator can produce action sequences that are
*guaranteed well-typed and currently permitted* — knowing nothing about geometry
at all. And the same declarations then serve as the oracle:

| The ontology says | So the harness checks |
|---|---|
| a parameter is `float > 0` | a generated radius is never zero or NaN |
| an operation needs two bodies | it is only attempted when two exist |
| it destroys two and creates one | the body count really fell by one |
| it is reversible | undo restores the prior state exactly, and redo the next |
| an invariant holds | it is re-checked after every single action |

```rust
let mut world = GeometryWorld::sandboxed();
assert_conformant(&mut world, Campaign::default().with_actions(60));
```

### Refusing a permitted action is a defect

The harness treats a refusal of an action whose declared preconditions *held* as
a reportable bug — either the specification is wrong or the guard is, and both
matter.

This is not theoretical. It caught a real design flaw during development: a
sandboxed world listed `import`, `export` and `tile` in its ontology and then
refused every call to them. The fix was not to silence the check but to change
the design — a sandboxed world's ontology now omits those operations entirely,
because listing an operation that is always refused wastes an agent's turn and
teaches it nothing.

### Shrinking

A campaign failure arrives as a 200-action history, and the defect usually
depends on two of them. Reading the other 198 is the expensive part of
debugging, so `shrink` delta-debugs the sequence down to its essential core.

## Values and types

A small, closed value language, because the whole point is to be readable by
something that is not this program. Every variant has an unambiguous JSON
encoding.

Ranges carry their exclusivity: the difference between `radius >= 0` and
`radius > 0` is the difference between a valid parameter and a degenerate solid,
and a generator that cannot express it produces failing actions that are not
bugs.

Non-finite values are always outside every range, whatever the bounds. A NaN
dimension is how a bad parameter turns into a degenerate solid several operations
later, so it is rejected where it arrives — and reported as "not a finite
number", not as "out of range", which would be a misleading thing to tell an
agent trying to fix it.

### Optional is not the same as has-a-default

`ParamDef` distinguishes three states: required, optional with a default, and
optional with **no** default. The third exists because some parameters are
genuinely optional and any default would be a lie.

The case that forced it: `assume_frame` on an import. Omitting it means "let the
file declare its own units". Giving it a default meant that default was applied
unconditionally — silently discarding the millimetres a STEP file had declared.

## Errors an agent can act on

Every rejection carries what is needed to fix it, not only what went wrong:

```
`simplify` requires `ratio` (float): fraction of faces to keep
`add_primitive` argument `size`: x = -1 is outside > 0
there is no operation `simplfy`; did you mean `simplify`?
`measure` requires count(mesh) >= 1 (currently 0)
```

And the engine distinguishes **refusal** from **failure** throughout: a refusal
means change the request, a failure means stop. That distinction survives into
the CLI's exit codes, the Python exceptions, the C ABI's `recoverable` flag and
Unreal's `bRecoverable` — because it is what stops an agent looping on an
operation that will never work.

## Projection onto tool schemas

`iron ontology --tools` emits plain JSON Schema, usable unchanged as an MCP tool
list, an OpenAI function definition or an Anthropic tool definition.

The projection is deliberately one-way. The ontology is richer than JSON Schema
can express, so what does not survive — preconditions, effects, reversibility —
is folded into each tool's description, where an agent will actually read it:

```
merge two meshes into one

Requires: count(mesh) >= 2.

Effect: creates 1 mesh, destroys 2 mesh.

Returns: the id of the merged mesh.

Changes state; can be undone.
```

`additionalProperties: false` is set on every tool, so an agent's typo becomes a
correctable error rather than an argument that is silently ignored.

## Serving it over MCP

`iron serve` is a Model Context Protocol server, not a protocol of this engine's
own that happens to resemble one. A client that speaks MCP connects and works,
with no shim written for IronGeometryConverter in particular.

| Method | Answers with |
|---|---|
| `initialize` | negotiated `protocolVersion`, the `capabilities` actually implemented, `serverInfo`, and `instructions` |
| `notifications/initialized` | nothing — it is a notification |
| `ping` | `{}` |
| `tools/list` | the ontology, projected |
| `tools/call` | `content`, `structuredContent`, and `isError` on a refusal |
| `describe` | the fuller discovery document, which MCP's handshake has nowhere to put |
| `observe`, `undo`, `redo`, `invariants` | the engine's own additions |

Four details are worth stating because each is a place a server that merely
looks MCP-shaped breaks:

**The handshake negotiates.** A client asking for a revision this server
implements is answered with that revision; one asking for anything else is told
what the server actually speaks. Echoing back whatever was requested is the easy
way to pass a handshake and fail on the next message.

**Notifications get no reply.** A JSON-RPC message with no `id` is a
notification, and answering one corrupts the stream — the client is not waiting
for a response and will match it against whatever it sends next.
`notifications/initialized` is sent by every client immediately after the
handshake, so a server that answers it fails at the first step. A message with
an explicit `null` id is rejected rather than treated as a notification, so a
malformed request cannot disappear silently.

**Capabilities are only what is implemented.** This server declares `tools` and
nothing else. Declaring `resources` or `prompts` would make a client call
methods it would then be told do not exist.

**`instructions` carries the ontology's summary and notes**, which is the one
field in the handshake meant for telling a model how to use the server — so an
agent that reads nothing else still gets the units rule before it acts.

## Invariants

Six, re-checked after every action in a conformance run:

| Invariant | Holds that |
|---|---|
| `indices_in_range` | every face index refers to a vertex that exists |
| `positions_finite` | no coordinate is NaN or infinite |
| `attributes_sized` | every attribute buffer matches its domain's element count |
| `scene_acyclic` | the scene is a forest, so every node has one world transform |
| `references_resolve` | every geometry reference names something that exists |
| `frame_orthogonal` | the coordinate frame names three perpendicular axes |

An unknown invariant id must return an error, so that declaring one and
forgetting to implement it fails a test rather than silently passing for ever.

## Provenance

Every operation that changes anything records what it did. A document that has
silently been through two unit conversions looks exactly like one that has been
through none, and without a record the only way to find the wrong step is to
repeat the whole chain by hand.

```
$ iron call history '{}' --input converted.glb
import: read 48210 bytes of glb
convert_frame: ZPos/millimetre -> YPos/metre, winding reversed
postprocess.weld_vertices: welded 1284 vertices
```

Provenance travels into the `.igx` archive too, so a conversion chain stays
auditable across a save.

## Reading it

```bash
iron ontology           # a listing, with * marking operations that mutate
iron ontology --json    # the full discovery document
iron ontology --tools   # just the tool definitions
```

Or from any host: `iron_describe` in C, `world.describe()` in Python,
`DescribeOperations` in Unreal, `world.Describe()` in .NET.

## What the harness has actually caught

Not a hypothetical benefit. Every one of these was found by a conformance
campaign and required a design change rather than a silenced check:

| Defect | The fix |
|---|---|
| A sandboxed world advertised `import`, `export` and `tile`, then refused every call | A sandboxed world's ontology omits them, because listing an always-refused operation wastes an agent's turn |
| `mass_properties` refused open meshes, but declared only `count(mesh) >= 1` | The watertight precondition is now declared, so an agent reads it instead of discovering it by being refused |
| `compare` refused a mesh against itself | It answers zero, which is both correct and useful — the restriction was undeclarable *because* it was wrong |
| A conformance run took minutes instead of seconds | Two real performance defects: `Adjacency::neighbors` was `O(E)` per vertex, and decimation scanned every face per collapse |
| `distance_field` and `occupancy_field` refused an inside-out mesh, having declared only `watertight` | The check was removed, not declared. A closed surface bounds the same region whichever way it is wound, and the winding is recoverable from the sign of its own volume, so the field is computed correctly for either — see below |

Two of those are worth dwelling on.

A campaign that composes operations at their declared limits is a stress test
nobody wrote: `add_primitive` at maximum tessellation followed by `subdivide` at
maximum depth found an `O(F²)` loop that every unit test had been too small to
expose.

And the encoding defect was found nine actions into the *first* campaign ever
run against those operations. The declared precondition was `watertight`, which
means closed, manifold and **consistently** wound — not outward-wound — while
the implementation separately insisted on the latter. The campaign reached a
perfectly legal inside-out mesh and the operation refused something the schema
had promised.

The first instinct was to declare the missing condition, as `mass_properties`
had done. The better answer was that the condition should not exist. It was
undeclarable for the same reason `compare`'s was: because it was wrong. This is
the pattern to watch for — a precondition the type language cannot express is
sometimes a gap in the language, and sometimes a restriction that should be
deleted, and the harness is what forces the question.

### Covering operations the ontology bounds generously

The encodings needed two additions before a campaign could reach them at all,
and both are honest about their own limits.

`ParamDef::sampling_range` separates *legal* from *cheap*. `distance_field`
declares `resolution <= 256` because a caller may genuinely ask for it, and the
generator draws from 1 to 12 because a campaign has to finish — the cost is
cubic. The declared bound is still the only thing projected into the tool
schema, and `validate` rejects a hint that is not inside it, so a hint can
narrow what is generated and never widen it into producing an illegal action.

`Campaign::excluding` leaves operations out. It should stay empty wherever
possible, because an excluded operation is an untested one. `import`, `export`
and `tile` are excluded from the encoding campaign because their real
precondition — a path whose extension names a writable format, or a file that
exists — is not expressible as `Text`, so a generated name like `alpha47` is
legitimately refused and the harness would report that refusal as a defect.
That is a genuine gap in the type language, stated rather than worked around.

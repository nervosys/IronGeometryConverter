# Plugins

Six hosts, one C function.

## The design

A conventional binding exposes one function per operation. With forty
operations that is forty signatures to declare, forty to bind in Python, forty
to marshal in C#, and forty to keep in step every time the engine changes — six
times over, once per host. In practice they do not stay in step, and the plugins
quietly become subsets of the engine.

So the C ABI is five functions, and the interesting one is `iron_call`: it takes
the same JSON request the RPC server takes and returns the same JSON response.
Adding an operation to the ontology makes it callable from Blender, FreeCAD,
Unreal, Isaac Sim, SolidWorks and AutoCAD with no binding work at all, because
none of them binds operations — they bind *one* function.

```c
IronWorld *w = iron_world_new();
char *r = iron_call(w, "{\"name\":\"import\",\"arguments\":{\"path\":\"bracket.step\"}}");
printf("%s\n", r);
iron_string_free(r);
iron_world_free(w);
```

`iron_describe` returns the ontology, so a host can discover what it can do
rather than hard-coding a list.

## Building the library

```bash
cargo build --release -p iron-ffi
```

Produces `irongeometryconverter.dll` (Windows), `libirongeometryconverter.so` (Linux) or
`libirongeometryconverter.dylib` (macOS) in `target/release`, plus the C header at
`crates/iron-ffi/include/irongeometryconverter.h`.

Every plugin finds it the same way:

1. `$IRONGEOMETRYCONVERTER_LIB` — a full path to the library.
2. `$IRONGEOMETRYCONVERTER_HOME/target/release` — a checkout.
3. Beside the binding itself, for a packaged plugin that ships it.
4. The system loader's search path.

## Python hosts

Blender, FreeCAD and Isaac Sim are all Python, and all three use the single
binding in `plugins/python/irongeometryconverter`. Verify it first:

```bash
export IRONGEOMETRYCONVERTER_LIB=/path/to/target/release/libirongeometryconverter.so
cd plugins/python && python -m irongeometryconverter
```

```
IronGeometryConverter 0.1.0
15 operations available
a 10 x 20 x 30 box measures 6000.0
ok
```

If that works, every Python host will.

### Blender

Copy `plugins/blender/irongeometryconverter_blender` into Blender's `scripts/addons`,
then enable "IronGeometryConverter" in Preferences → Add-ons.

Adds File → Import/Export entries and a sidebar panel. Blender reads several of
these formats already, and for a glTF asset its own importer is the better
choice; what this adds is the CAD path — reading a STEP solid, recovering the
units it declares, converting into Blender's Z-up metres, repairing the
topology, and saying what each step cost. Blender's own STL importer assumes the
numbers are metres, which is why a 40 mm bracket arrives 40 m wide.

### FreeCAD

Copy `plugins/freecad/IronGeometryConverter` into FreeCAD's `Mod` folder
(`~/.local/share/FreeCAD/Mod` or `%APPDATA%/FreeCAD/Mod`), then pick
"IronGeometryConverter" from the workbench selector.

FreeCAD's OpenCASCADE kernel reads STEP better than this engine does, so the
workbench does not compete with it. It adds the route *out* — to glTF, USD and
tiled archives with units and handedness converted — plus repair, measurement
and the differentiable optimiser.

### Isaac Sim / Omniverse

Add `plugins/isaacsim` to Kit's extension search path and enable
`irongeometryconverter.isaac`.

Getting CAD into a physics simulation sounds like file conversion and is mostly
a units-and-topology problem: a millimetre part in a metre stage is a thousand
times too large and the simulation does not complain; a collider needs a closed,
outward-facing mesh to have a mass at all; a multi-body STL is one mesh to the
file and several rigid bodies to the simulator. The extension does all three and
reports what it did.

## Unreal Engine

Copy `plugins/unreal/IronGeometryConverter` into your project's `Plugins` folder, stage
the header and built library into
`Plugins/IronGeometryConverter/ThirdParty/IronGeometryConverter/{include,lib/<Platform>}`, and
regenerate project files.

`UIronGeometryConverterSubsystem` is blueprint-callable. `ImportForUnreal` does the three
conversions Unreal needs together — millimetres to centimetres, axes, and
triangle winding, because Unreal is left-handed and almost everything else is
not. Doing any two of the three is what produces the mirrored, inside-out model.

`ExecuteJson` reaches any operation the engine offers, including ones added after
the plugin was written. That is not a claim about the design — it is checked in
a real editor, against three operations added to the schema long after this
plugin was last touched.

**Build it from a short directory.** Unreal refuses to build when an
intermediate path exceeds 260 characters and its own intermediates add roughly
150 to whatever you give it, so a project nested a few levels into a temporary
directory fails before compiling anything. The failure reads
`Result: Failed (OtherCompilationError)` under a wall of listed paths and does
not say what is wrong. `plugins/tests/run_in_hosts.py` builds under a short
fixed root for this reason.

### What building it first revealed

This plugin was written, documented and shipped without ever being compiled, and
the first build found two defects that made it entirely non-functional. Both are
recorded here because neither was reachable by reading the code, and neither
could have been caught by the stub harness — there is no stub for a linker.

| Defect | Why nothing else could catch it |
|---|---|
| `IronGeometryConverter.Build.cs` did not depend on `Projects`, which supplies `IPluginManager` | `Interfaces/IPluginManager.h` resolves through Core's include paths, so the file **compiles**. Only the linker knows the module was never declared. |
| The module had no `IMPLEMENT_MODULE` | It compiles *and* links. The DLL is produced correctly and simply has no entry point, so the editor loads it and reports `module 'IronGeometryConverter' could not be initialized successfully after it was loaded`, then crashes. |

The second is the one worth remembering: every other layer was correct. The
subsystem, the C ABI marshalling, the unit conversions and the geometry all
worked the moment the module could start. None of it was reachable.

## SolidWorks

Build `plugins/dotnet/IronGeometryConverter.Net` and `plugins/solidworks` as a class
library against the SolidWorks interop assemblies, then register it:

```
regasm /codebase IronGeometryConverterAddIn.dll
```

`irongeometryconverter.dll` must sit beside it or on the PATH.

SolidWorks exports STEP and STL perfectly well; what it does not do is get a part
into a runtime with units and handedness converted, or tell you what an export
discarded. The add-in adds "Export for runtime", "Check for printing" — which
reports whether the tessellated body is actually watertight, a question a slicer
needs answered and SolidWorks does not ask — and "Write a tiled archive".

## AutoCAD

Build `plugins/dotnet/IronGeometryConverter.Net` and `plugins/autocad` against AutoCAD's
managed API, then `NETLOAD` the assembly.

| Command | Does |
|---|---|
| `IGEXPORT` | write the drawing's solids to another format |
| `IGIMPORT` | read a model into the drawing as a mesh |
| `IGCHECK` | report whether the geometry is watertight, and what would fix it |
| `IGCALL` | run any engine operation by name, for scripting |

AutoCAD reads and writes DXF better than this engine does. What it lacks is the
route between a drawing and the rest of the 3D world with `$INSUNITS` honoured —
a DXF that declares inches and one that declares nothing look identical to a
converter that ignores the header, and the difference is a factor of 25.4.

## As an agent tool server

No plugin needed:

```bash
iron serve
```

Line-delimited JSON on stdin and stdout, in MCP's shape.

```json
{"method":"tools/list"}
{"method":"tools/call","params":{"name":"import","arguments":{"path":"part.step"}}}
```

`iron serve --sandboxed` refuses filesystem access *and* omits the file
operations from the advertised ontology — because listing an operation that is
always refused wastes an agent's turn and teaches it nothing.

## Verification

The plugins are exercised by `plugins/tests`, which stubs each host API with an
implementation that *behaves* — `obj_export` writes a genuine OBJ the engine
then reads, `Mesh.Mesh` parses one back, `DefinePrim` builds a real prim tree —
and runs the plugin code unmodified against the real engine.

```bash
export IRONGEOMETRYCONVERTER_LIB=$PWD/target/release/libirongeometryconverter.so
python -m unittest discover plugins/tests -v     # 31 tests
```

That catches a wrong operation name, an argument the ontology refuses, geometry
handed over in the wrong units, a registration that does not undo itself, and an
error path that reports success. It does **not** catch anything depending on the
host's real behaviour.

For that there is a second harness, which runs the plugin's own code inside the
real application:

```bash
python plugins/tests/run_in_hosts.py
```

**FreeCAD is verified this way** — 14 checks inside FreeCAD 1.1.3, loading the
actual workbench in FreeCAD's own interpreter, tessellating a real `Part` solid
and driving all five commands, with the volume, area, centroid and unit checked
against values that follow arithmetically from the solid's dimensions.

The other five hosts are **not yet verified in-host**: Blender is the next
tractable one (`--background --python`); Isaac Sim needs an Omniverse Kit
runtime; Unreal needs a project with the Python plugin enabled; SolidWorks and
AutoCAD need COM automation and a licence. A host that is not installed is
reported as not run, never as passed.

See [plugins/tests/README.md](../plugins/tests/README.md).

The C ABI is verified separately by `crates/iron-ffi/examples/abi_smoke.c`,
which compiles against the published header and links the built library — so a
header that has drifted from the implementation fails here rather than in
someone else's build.

The .NET binding is verified the same way by `plugins/dotnet/build_and_test.py`,
which finds whichever C# compiler is already present — a standalone SDK, or the
Roslyn that ships with Visual Studio — compiles `SmokeTest.cs` against the
installed runtime and runs it against the real library. That is what checks the
things interop gets silently wrong: a `DllImport` signature that has drifted, a
returned pointer read as ANSI rather than UTF-8, a string freed by the wrong
allocator. If no compiler is present it says so and exits zero, because an absent
optional toolchain is not a broken repository — but that means a green run is
only meaningful when its first lines name a compiler.

## Memory and threading

Every string the library returns must be released with `iron_string_free`, never
the host's `free`: on Windows the two may be different heaps, and the corruption
surfaces somewhere unrelated much later. A world is not internally synchronised —
one per thread, or your own lock. Separate worlds share nothing.

Nothing aborts and nothing unwinds into a host's stack: every entry point catches
panics and converts them into a JSON error, so a bug in the engine becomes a
message the host can report rather than a process that vanishes.

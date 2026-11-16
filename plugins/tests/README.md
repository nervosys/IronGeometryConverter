# Plugin tests

Runs each host plugin's real code against the real engine, with the host APIs
stubbed.

## Why

The plugins cannot be tested inside Blender, FreeCAD or Isaac Sim without
installing them. So the next best thing is done here: the host APIs are stubbed
with implementations that *behave* rather than merely record — `obj_export`
writes a genuine OBJ that the engine then reads, `Mesh.Mesh` really parses one
back, `DefinePrim` builds a real prim tree — and the plugin code runs unmodified
with the genuine engine underneath.

A mock that records calls proves the plugin *called* something. These stubs
prove the data was right, which is where plugin bugs actually live.

## What it catches

- An engine operation named wrongly, or given an argument the ontology refuses.
- Geometry handed over in the wrong units — the failure this whole engine exists
  to prevent, and the one a recording mock cannot see.
- A registration that raises, or one that does not undo itself.
- An error path that reports success, or reports a failure as a warning.
- An operator missing the id or label its host requires.
- An encoding written for a model: that the `.npy` a host produces is readable
  by something other than the writer, that its shape matches what the manifest
  advertises, that the same seed gives the same bytes on disk, and that the
  transform back to real units travels with it. Parsed by hand rather than with
  `numpy`, because the whole point of writing `.npy` is that a reader which is
  not this engine can open it — and because most of these hosts ship no `numpy`.

## What it cannot catch

Anything that depends on the host's real behaviour: whether Blender renders an
`EnumProperty` with these items, whether `TOPBAR_MT_file_import` is still the
right menu in the installed version, whether FreeCAD's tessellator produces what
its stub pretends, whether Omniverse's real `UsdPhysics` accepts the prims. Each
stub module documents its own limits.

**These tests are not a substitute for loading each plugin into its host once.**

## Running inside the real hosts

`run_in_hosts.py` closes that gap for whichever hosts are actually installed. It
runs the plugin's own code inside the real application, against real geometry,
and checks the numbers against values known exactly.

```bash
cargo build --release -p iron-ffi
python plugins/tests/run_in_hosts.py
```

A host that is not installed is reported as **not run** — never as passed.
"We did not check" and "we checked and it was fine" are different facts, and a
harness that collapses them starts lying at exactly the moment it matters.

### Status

| Host | In-host verification |
|---|---|
| FreeCAD | **Verified** — 14 checks inside FreeCAD 1.1.3 (`hosts/freecad_in_host.py`) |
| Unreal | **Verified** — 21 checks inside Unreal 5.8, after building the plugin (`hosts/unreal_in_host.py`) |
| Blender | Not yet — `--background --python` makes this the next tractable one |
| Isaac Sim | Not yet — needs an Omniverse Kit runtime |
| SolidWorks | Not yet — COM automation, Windows and a licence |
| AutoCAD | Not yet — COM automation, Windows and a licence |

### What the Unreal run covers, and why it found things nothing else could

Unreal is the only plugin written in C++, which changes what "untested" means.
The five Python plugins at least *execute* against stubs: their code runs, their
arguments reach the engine, their error paths are taken. The C++ subsystem could
not be run at all without the real engine, so until this harness existed every
`UFUNCTION` signature, every include and every line of `IronGeometryConverter.Build.cs`
was an assumption no compiler had ever seen.

The first build found two defects that made the plugin non-functional: a missing
`Projects` module dependency, which compiles and fails at link, and a missing
`IMPLEMENT_MODULE`, which compiles *and* links and then cannot load. See
[docs/PLUGINS.md](../../docs/PLUGINS.md#what-building-it-first-revealed).

Once it loaded, the run checks the things only a real host can show: that the
engine library loads through Unreal's own dynamic loader rather than `ctypes`,
that a STEP file's declared millimetres are converted to Unreal's centimetres
with the winding reversed — a format that declares its units, deliberately,
because an OBJ round trip loses them and would only prove that a default was
applied — and that operations added to the ontology after the plugin was written
are reachable from it with no Unreal code changed.

It is the slowest check here: a cold build is a couple of minutes, and it is the
only host that can fail before a single assertion runs.

### What the FreeCAD run covers, and the one thing it does not

It loads the actual workbench module in FreeCAD's own interpreter (Python 3.11,
a different one from the stub harness), builds a real `Part` solid, and drives
all five commands. The volume, area and centroid are checked against values that
follow arithmetically from the box's dimensions, and the unit is checked
explicitly — a plugin that let the engine assume metres would scale a part by a
thousand and still look plausible.

`FreeCADGui.Selection` genuinely does not exist in `freecadcmd`, so
`commands._selection` is the one call replaced. Everything downstream of it is
real: the tessellation, `Mesh.write`, the engine, and the files that come out.
That leaves exactly one line unverified, and it is the line a human exercises the
instant they click the toolbar button.

## Running

```bash
cargo build --release -p iron-ffi
export IRONGEOMETRYCONVERTER_LIB=$PWD/target/release/libirongeometryconverter.so   # or .dll / .dylib
python -m unittest discover plugins/tests -v
```

The whole suite skips itself with a message if the engine library is not
loadable, so it is safe to run in an environment that has not built it.

The .NET plugins (SolidWorks, AutoCAD) are covered separately by
`plugins/dotnet/build_and_test.py`, which compiles and runs a smoke test against
the real library using whichever C# compiler is already installed. Like this
harness, it skips rather than fails when the toolchain is absent — so a green run
only means something if its first lines name a compiler.

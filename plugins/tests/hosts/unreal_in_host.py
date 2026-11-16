"""The Unreal subsystem, exercised inside a real Unreal Editor.

Run by ``plugins/tests/run_in_hosts.py``; not a standalone script, because
``import unreal`` only works inside Unreal's own embedded interpreter.

What this covers that nothing else can
--------------------------------------
Unreal is the one plugin written in C++, and that changes what "untested" means.
The five Python plugins can at least be run against stubs: their code executes,
their arguments reach the engine, their error paths are taken. The C++ subsystem
cannot be run at all without the real engine, so until this script existed,
every ``UFUNCTION`` signature, every include, and every dependency in
``IronGeometryConverter.Build.cs`` was an assumption that had never been put to a
compiler.

So the first thing this verifies is not in the assertions below: it is that the
module compiles and loads. By the time this script runs, Unreal has built
``UnrealEditor-IronGeometryConverter.dll``, loaded it, constructed the subsystem, and
exposed it to Python — none of which had ever happened before.

What it then checks
-------------------
- The engine library loads *through Unreal's own dynamic loader*, which is a
  different path from ``ctypes`` and a different working directory. A
  ``PublicDelayLoadDLLs`` entry that is wrong fails here and nowhere else.
- Unreal's convention is applied: centimetres, Z-up, left-handed. This is the
  failure the whole engine exists to prevent, and the one that a stub cannot
  see because a stub has no convention of its own.
- ``ExecuteJson`` reaches operations that did not exist when the plugin was
  written. That is the ontology-first claim stated as a test: the encodings were
  added to the schema today, and no Unreal code was touched.

Results go through a file rather than stdout, for the same reason the FreeCAD
probe does it: the host writes plenty of its own chatter to the terminal, and a
runner cannot reliably pick one from the other.
"""

import json
import os
import sys

RESULTS = []


def check(condition: bool, what: str) -> None:
    RESULTS.append((bool(condition), what))
    print("IRON| " + ("ok    " if condition else "FAIL  ") + what)


def _message(result) -> str:
    """The human-readable text of an FIronGeometryConverterResult, however it is exposed."""
    for attribute in ("message", "Message"):
        if hasattr(result, attribute):
            return str(getattr(result, attribute))
    return str(result)


def _ok(result) -> bool:
    """Whether an FIronGeometryConverterResult reports success.

    `bSucceeded` in C++; Unreal strips the Hungarian `b` and snake-cases the
    rest, so Python sees `succeeded`. The alternatives are listed because that
    convention has changed across engine versions and this probe should survive
    it.

    Raising when none of them is present is deliberate. An earlier version
    returned False instead, which silently scored every successful call as a
    failure *and* made `assert not _ok(refused)` pass for the wrong reason — a
    check that proved nothing while looking green.
    """
    for attribute in ("succeeded", "b_succeeded", "bSucceeded"):
        if hasattr(result, attribute):
            return bool(getattr(result, attribute))
    raise AttributeError(
        "FIronGeometryConverterResult exposes no recognised success field; it has: "
        + ", ".join(sorted(a for a in dir(result) if not a.startswith("_")))
    )


def main(out_dir: str) -> int:
    import unreal

    subsystem = unreal.get_engine_subsystem(unreal.IronGeometryConverterSubsystem)
    check(subsystem is not None, "the subsystem is exposed to Unreal's Python API")
    if subsystem is None:
        return _write(out_dir)

    # -- the library, loaded by Unreal rather than by ctypes -----------------
    check(subsystem.is_available(), "the engine library loads inside Unreal")
    version = subsystem.get_engine_version()
    check(bool(version), f"the engine reports its version: {version}")

    # -- the ontology, over the C ABI, from C++ -----------------------------
    ontology_text = subsystem.describe_operations()
    check(bool(ontology_text), "the ontology comes back through the subsystem")
    try:
        ontology = json.loads(ontology_text)
    except Exception as exc:  # noqa: BLE001 - reported, not raised
        check(False, f"the ontology is valid JSON ({exc!r})")
        return _write(out_dir)

    names = [tool.get("name") for tool in ontology.get("tools", [])]
    check(len(names) > 10, f"the ontology lists {len(names)} operations")
    check("add_primitive" in names, "add_primitive is offered")

    # The claim this is really here to test: operations added to the schema
    # today are callable from a host whose code was not touched.
    encodings = [n for n in ("sample_surface", "distance_field", "occupancy_field") if n in names]
    check(
        len(encodings) == 3,
        f"operations added after this plugin was written are reachable: {encodings}",
    )

    # -- geometry, in Unreal's convention -----------------------------------
    created = subsystem.execute_json("add_primitive", json.dumps({
        "shape": "box",
        "size": [100.0, 200.0, 300.0],
    }))
    check(_ok(created), f"a primitive can be created: {_message(created)}")

    described = subsystem.describe()
    said = _message(described)
    check(_ok(described), "the document can be described")
    check("1" in said or "mesh" in said.lower(), f"the document reports its contents: {said}")

    # -- an encoding, written from inside Unreal ----------------------------
    encode_dir = os.path.join(out_dir, "encoded")
    encoded = subsystem.execute_json("sample_surface", json.dumps({
        "mesh": 1,
        "directory": encode_dir,
        "count": 256,
        "seed": 5,
    }))
    check(_ok(encoded), f"an encoding runs from inside Unreal: {_message(encoded)}")

    manifest_path = os.path.join(encode_dir, "manifest.json")
    check(os.path.isfile(manifest_path), "the manifest lands where the result says")
    if os.path.isfile(manifest_path):
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        check(manifest.get("seed") == 5, "the manifest records the seed it was given")
        shapes = {entry["name"]: entry["shape"] for entry in manifest.get("arrays", [])}
        check(shapes.get("points") == [256, 3], f"points came out {shapes.get('points')}")
        check(
            os.path.isfile(os.path.join(encode_dir, "points.npy")),
            "the array itself was written",
        )

    # -- units: the conversion this plugin exists for ------------------------
    #
    # The document is in millimetres. Unreal works in centimetres, and the
    # plugin is supposed to convert on the way in. Checked by writing the box
    # out and reading it back through ImportForUnreal, which is the path a user
    # actually takes.
    # STEP rather than OBJ, and the choice is the whole point: OBJ records no
    # unit at all, so a round trip through it cannot demonstrate unit
    # preservation — the importer would be converting *unitless* input, which
    # proves only that a default was applied. STEP declares its units, so this
    # exercises the conversion a real CAD hand-off depends on.
    exported = os.path.join(out_dir, "box.step")
    written = subsystem.execute_json("export", json.dumps({"path": exported}))
    check(_ok(written), f"the document can be exported: {_message(written)}")

    if os.path.isfile(exported):
        imported = subsystem.import_for_unreal(exported, unreal.IronGeometryConverterPurpose.FAITHFUL)
        said = _message(imported).lower()
        check(_ok(imported), f"a declared-unit file imports into Unreal: {said}")
        # 100 x 200 x 300 mm is 10 x 20 x 30 cm. A model arriving ten times too
        # large is the commonest failure moving CAD into a game engine, and it
        # happens exactly when the source unit is ignored.
        check(
            "millimetre" in said and "centimetre" in said,
            f"the file's declared millimetres are converted, not assumed: {said}",
        )

    # -- refusal, across the ABI and into Blueprint-visible structs ---------
    refused = subsystem.execute_json("add_primitive", json.dumps({
        "shape": "box",
        "size": [-1.0, 1.0, 1.0],
    }))
    check(not _ok(refused), "an out-of-range argument is refused, not accepted")
    check("size" in _message(refused), f"the refusal names the argument: {_message(refused)}")

    # -- undo, over the same boundary ---------------------------------------
    check(subsystem.undo(), "undo works through the subsystem")

    return _write(out_dir)


def _write(out_dir: str) -> int:
    path = os.path.join(out_dir, "unreal_results.txt")
    with open(path, "w", encoding="utf-8") as handle:
        for passed, what in RESULTS:
            handle.write(("ok    " if passed else "FAIL  ") + what + "\n")
    failures = sum(1 for passed, _ in RESULTS if not passed)
    print(f"IRON| {len(RESULTS)} checks, {failures} failed")
    return 1 if failures else 0


if __name__ == "__main__":
    # Unreal runs this with `-run=pythonscript -script=...`, which gives no
    # arguments, so the output directory travels in the environment.
    sys.exit(main(os.environ.get("IRONGEOMETRYCONVERTER_OUT", os.getcwd())))

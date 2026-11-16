"""The FreeCAD workbench, exercised inside a real FreeCAD.

Run by ``plugins/tests/run_in_hosts.py``; not a standalone script, because it
has to be executed *by* ``freecadcmd`` rather than by an ordinary interpreter —
``import FreeCAD`` only works inside FreeCAD's own Python.

What this covers that the stub harness cannot
---------------------------------------------
``plugins/tests/test_plugins.py`` runs the plugin against hand-written stubs. It
is fast and catches most mistakes, but by construction it cannot catch anything
about the *real* host: a FreeCAD API that has changed shape, a tessellation that
produces something the engine rejects, a unit convention that is not what the
plugin assumed, or a binding that will not load in FreeCAD's interpreter — which
is a different Python from the one the stub harness runs on.

So this loads the actual workbench module, gives it actual `Part` geometry, and
checks the numbers against values that are known exactly.

The one substitution, and why
-----------------------------
``FreeCADGui.Selection`` does not exist in ``freecadcmd``: the module imports,
but selection is genuinely GUI-only. So ``commands._selection`` is replaced with
one that returns the document object directly. Everything downstream of it is
real — the tessellation, ``Mesh.write``, the engine, the file that comes out.

That leaves exactly one line of the command path unverified here, and it is the
line a human exercises the instant they click the toolbar button.
"""

import os
import sys

RESULTS = []


def check(condition: bool, what: str) -> None:
    """Record one assertion.

    Results are returned through a file rather than stdout. Inside FreeCAD
    ``print`` reaches FreeCAD's own console, which writes to the terminal handle
    directly and never passes through the pipe a parent process captures — so a
    runner reading stdout sees FreeCAD's chatter and none of this. A file is the
    one channel both ends agree on.
    """
    RESULTS.append((bool(condition), what))
    print("IRON| " + ("ok    " if condition else "FAIL  ") + what)


def main(repo: str, library: str, out_dir: str) -> int:
    sys.path.insert(0, os.path.join(repo, "plugins", "python"))
    sys.path.insert(0, os.path.join(repo, "plugins", "freecad", "IronGeometryConverter"))
    if library:
        os.environ["IRONGEOMETRYCONVERTER_LIB"] = library

    import FreeCAD

    # Capture what the plugin reports, which is the only thing a user sees.
    console = []
    for kind in ("PrintMessage", "PrintWarning", "PrintError"):
        def wrap(k, original):
            def record(text):
                console.append((k, text))
                return original(text)
            return record
        setattr(FreeCAD.Console, kind, wrap(kind, getattr(FreeCAD.Console, kind)))

    import irongeometryconverter
    check(bool(irongeometryconverter.version()), f"the binding loads in FreeCAD's Python {sys.version.split()[0]}")

    from irongeometryconverter_freecad import commands
    check(True, "the workbench module imports inside FreeCAD")

    import Part

    document = FreeCAD.newDocument("irongeometryconverter_host_test")
    bracket = document.addObject("Part::Feature", "Bracket")
    # 40 x 20 x 10 mm. Every number below follows from this and is exact:
    # volume 8000, area 2*(800 + 400 + 200) = 2800, centroid (20, 10, 5).
    bracket.Shape = Part.makeBox(40, 20, 10)
    document.recompute()
    FreeCAD.setActiveDocument(document.Name)

    check(abs(bracket.Shape.Volume - 8000.0) < 1e-9, "FreeCAD's own kernel says 8000 mm^3")

    commands._selection = lambda: [bracket]

    def run(label, action):
        """Run one command, returning what it told the user."""
        mark = len(console)
        try:
            action()
        except Exception as e:  # noqa: BLE001 - reporting it is the point
            check(False, f"{label} raised {e!r}")
            return ""
        return " ".join(text for _, text in console[mark:])

    # --- Measure ----------------------------------------------------------
    said = run("Measure", commands.Measure().Activated)
    check("8000" in said, "Measure reports 8000 mm^3 from FreeCAD's tessellation")
    check("2800" in said, "Measure reports 2800 mm^2 of surface")
    # The unit matters more than it looks: FreeCAD is millimetres, and a plugin
    # that let the engine assume metres would silently scale a part by 1000.
    check("millimetre" in said, "Measure reports millimetres, not the engine's default")
    check("watertight" in said.lower(), "Measure reports topology as well as size")

    # --- Element quality, on a real curved tessellation --------------------
    cylinder = document.addObject("Part::Feature", "Boss")
    cylinder.Shape = Part.makeCylinder(5, 40)
    document.recompute()
    commands._selection = lambda: [cylinder]
    said = run("Measure on a cylinder", commands.Measure().Activated)
    check("millimetre" in said, "a curved solid also round-trips through the engine")
    commands._selection = lambda: [bracket]

    # --- Repair -----------------------------------------------------------
    before = len(document.Objects)
    said = run("Repair", commands.Repair().Activated)
    check(bool(said), "Repair reports what it changed")
    check(len(document.Objects) > before, "Repair adds its result to the real document")

    # --- Optimise ---------------------------------------------------------
    said = run("Optimise", commands.Optimize().Activated)
    check("loss" in said, "Optimise reports the loss it descended")

    # --- Export and Tile, past the file dialog ----------------------------
    from PySide import QtGui

    exported = os.path.join(out_dir, "freecad_host_export.glb")
    QtGui.QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: (exported, ""))
    run("Export", commands.Export().Activated)
    check(
        os.path.isfile(exported) and os.path.getsize(exported) > 0,
        "Export writes a real glTF through the plugin's own path",
    )

    archive = os.path.join(out_dir, "freecad_host_tiles.igx")
    QtGui.QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: (archive, ""))
    run("Tile", commands.Tile().Activated)
    check(
        os.path.isfile(archive) and os.path.getsize(archive) > 0,
        "Tile writes a real .igx archive",
    )

    # --- Cancelling must do nothing ---------------------------------------
    QtGui.QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: ("", ""))
    mark = len(console)
    commands.Export().Activated()
    check(len(console) == mark, "cancelling the dialog writes nothing and says nothing")

    failures = [what for ok, what in RESULTS if not ok]
    print(f"IRON| {'PASSED' if not failures else 'FAILED (%d)' % len(failures)} "
          f"({len(RESULTS)} checks)")

    with open(os.path.join(out_dir, "freecad_results.txt"), "w", encoding="utf-8") as handle:
        for ok, what in RESULTS:
            handle.write(("ok    " if ok else "FAIL  ") + what + "\n")

    return 1 if failures else 0

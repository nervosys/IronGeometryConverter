"""The workbench's commands.

Each one is the same three steps: hand FreeCAD's selection to the engine,
run an operation, report what it said. The engine's own refusals become
FreeCAD warnings and its failures become errors, so the distinction between
"change what you asked for" and "something broke" survives into the UI.
"""

import os
import tempfile

import FreeCAD
import FreeCADGui

import irongeometryconverter

# FreeCAD works in millimetres, Z-up, right-handed.
FREECAD_FRAME = "cad_mm"

# How finely a shape is tessellated on the way out. FreeCAD measures this as a
# linear deviation in millimetres; 0.1 mm is a reasonable default for parts of
# the size FreeCAD is usually used for, and coarse enough not to produce
# hundred-megabyte intermediates from a fillet.
TESSELLATION_DEVIATION = 0.1


def _selection():
    return FreeCADGui.Selection.getSelection()


def _stage_selection(directory: str) -> str | None:
    """Write the selected shapes to an OBJ the engine can read.

    Tessellated here rather than handed over as B-rep, because this engine is
    explicitly not a solid kernel — FreeCAD's is better and is already loaded.
    The deviation is stated so the approximation is visible rather than assumed.
    """
    import Mesh

    selected = _selection()
    if not selected:
        return None

    combined = Mesh.Mesh()
    for obj in selected:
        shape = getattr(obj, "Shape", None)
        if shape is not None:
            combined.addMesh(Mesh.Mesh(shape.tessellate(TESSELLATION_DEVIATION)))
        elif hasattr(obj, "Mesh"):
            combined.addMesh(obj.Mesh)

    if combined.CountFacets == 0:
        return None

    path = os.path.join(directory, "selection.obj")
    combined.write(path)
    return path


def _run(description: str, body):
    """Run an engine call, reporting its outcome through FreeCAD's console."""
    try:
        return body()
    except irongeometryconverter.Refused as e:
        FreeCAD.Console.PrintWarning(f"IronGeometryConverter: {description} was declined: {e}\n")
    except irongeometryconverter.EngineFailure as e:
        FreeCAD.Console.PrintError(f"IronGeometryConverter: {description} failed: {e}\n")
    return None


def _message(result) -> str:
    return irongeometryconverter.message_of(result) if result else ""


def _import_selection(world, path: str) -> bool:
    # FreeCAD's OBJ carries no units, so the frame is stated rather than
    # guessed. Getting this wrong is how a 40 mm bracket becomes 40 m.
    return _run("reading the selection", lambda: world.load(path, assume_frame=FREECAD_FRAME)) is not None


class _Command:
    """Base for the workbench's commands."""

    name = ""
    label = ""
    tip = ""
    icon = ""

    def GetResources(self):
        return {
            "Pixmap": self.icon,
            "MenuText": self.label,
            "ToolTip": self.tip,
        }

    def IsActive(self):
        return bool(FreeCAD.ActiveDocument)


class Export(_Command):
    name = "IronGeometryConverter_Export"
    label = "Export for a runtime"
    tip = "Write the selection as glTF, USD or another runtime format, converting units and handedness"
    icon = "IronGeometryConverter_Export.svg"

    def Activated(self):
        from PySide import QtGui

        path, _ = QtGui.QFileDialog.getSaveFileName(
            None,
            "Export via IronGeometryConverter",
            "",
            "All supported (*.glb *.gltf *.usda *.stl *.obj *.ply *.step *.igx)",
        )
        if not path:
            return

        # Chosen from the extension, because that is what the user just typed.
        frame = {
            ".glb": "gltf",
            ".gltf": "gltf",
            ".usda": "isaac_sim",
            ".usd": "isaac_sim",
        }.get(os.path.splitext(path)[1].lower(), FREECAD_FRAME)

        with tempfile.TemporaryDirectory() as directory:
            staged = _stage_selection(directory)
            if staged is None:
                FreeCAD.Console.PrintWarning("IronGeometryConverter: nothing suitable is selected\n")
                return

            with irongeometryconverter.World() as world:
                if not _import_selection(world, staged):
                    return
                _run("converting the frame", lambda: world.to_host(frame=frame))
                written = _run("writing the file", lambda: world.save(path))

        if written:
            FreeCAD.Console.PrintMessage(f"IronGeometryConverter: {_message(written)}\n")


class Repair(_Command):
    name = "IronGeometryConverter_Repair"
    label = "Repair for printing"
    tip = "Weld, drop degenerate faces, unify winding and orient outward, reporting each change"
    icon = "IronGeometryConverter_Repair.svg"

    def Activated(self):
        import Mesh

        with tempfile.TemporaryDirectory() as directory:
            staged = _stage_selection(directory)
            if staged is None:
                FreeCAD.Console.PrintWarning("IronGeometryConverter: nothing suitable is selected\n")
                return

            with irongeometryconverter.World() as world:
                if not _import_selection(world, staged):
                    return
                report = _run("repairing", lambda: world.prepare(target="printing"))
                if report is None:
                    return

                repaired = os.path.join(directory, "repaired.obj")
                _run("writing the result", lambda: world.save(repaired))

                mesh = Mesh.Mesh(repaired)

        document = FreeCAD.ActiveDocument
        obj = document.addObject("Mesh::Feature", "Repaired")
        obj.Mesh = mesh
        document.recompute()
        FreeCAD.Console.PrintMessage(f"IronGeometryConverter: {_message(report)}\n")


class Measure(_Command):
    name = "IronGeometryConverter_Measure"
    label = "Measure"
    tip = "Report surface area, enclosed volume, centroid and topology"
    icon = "IronGeometryConverter_Measure.svg"

    def Activated(self):
        with tempfile.TemporaryDirectory() as directory:
            staged = _stage_selection(directory)
            if staged is None:
                FreeCAD.Console.PrintWarning("IronGeometryConverter: nothing suitable is selected\n")
                return

            with irongeometryconverter.World() as world:
                if not _import_selection(world, staged):
                    return
                ids = world.mesh_ids()
                if not ids:
                    return
                measured = _run("measuring", lambda: world.measure(mesh=ids[0]))
                topology = _run("inspecting", lambda: world.inspect_mesh(mesh=ids[0]))

        for result in (measured, topology):
            if result:
                FreeCAD.Console.PrintMessage(f"IronGeometryConverter: {_message(result)}\n")


class Optimize(_Command):
    name = "IronGeometryConverter_Optimize"
    label = "Optimise shape"
    tip = "Smooth and regularise the mesh by gradient descent, holding its volume"
    icon = "IronGeometryConverter_Optimize.svg"

    def Activated(self):
        import Mesh

        with tempfile.TemporaryDirectory() as directory:
            staged = _stage_selection(directory)
            if staged is None:
                FreeCAD.Console.PrintWarning("IronGeometryConverter: nothing suitable is selected\n")
                return

            with irongeometryconverter.World() as world:
                if not _import_selection(world, staged):
                    return
                ids = world.mesh_ids()
                if not ids:
                    return

                result = _run(
                    "optimising",
                    lambda: world.optimize(
                        mesh=ids[0],
                        smoothness=1.0,
                        even_edges=0.1,
                        # Holding the volume matters more in CAD than anywhere
                        # else: a smoothed part that has quietly shrunk no longer
                        # fits what it mates with.
                        hold_volume=50.0,
                        iterations=150,
                    ),
                )
                if result is None:
                    return

                optimised = os.path.join(directory, "optimised.obj")
                _run("writing the result", lambda: world.save(optimised))
                mesh = Mesh.Mesh(optimised)

        document = FreeCAD.ActiveDocument
        obj = document.addObject("Mesh::Feature", "Optimised")
        obj.Mesh = mesh
        document.recompute()
        FreeCAD.Console.PrintMessage(f"IronGeometryConverter: {_message(result)}\n")


class Tile(_Command):
    name = "IronGeometryConverter_Tile"
    label = "Write a tiled archive"
    tip = "Split the selection into independently loadable tiles as an .igx archive"
    icon = "IronGeometryConverter_Tile.svg"

    def Activated(self):
        from PySide import QtGui

        path, _ = QtGui.QFileDialog.getSaveFileName(
            None, "Write a tiled archive", "", "IronGeometryConverter archive (*.igx)"
        )
        if not path:
            return

        with tempfile.TemporaryDirectory() as directory:
            staged = _stage_selection(directory)
            if staged is None:
                FreeCAD.Console.PrintWarning("IronGeometryConverter: nothing suitable is selected\n")
                return

            with irongeometryconverter.World() as world:
                if not _import_selection(world, staged):
                    return
                written = _run("tiling", lambda: world.tile(path=path, faces_per_tile=8192))

        if written:
            FreeCAD.Console.PrintMessage(f"IronGeometryConverter: {_message(written)}\n")


_COMMANDS = (Export, Repair, Measure, Optimize, Tile)


def register():
    """Register every command with FreeCAD."""
    for command in _COMMANDS:
        FreeCADGui.addCommand(command.name, command())

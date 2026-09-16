"""A stub of the FreeCAD API, enough to run the workbench for real.

``Mesh.Mesh`` genuinely reads and writes OBJ, because the workbench's whole job
is to hand geometry to the engine and take it back — and a stub that pretended
to do that would leave the one interesting path untested.
"""

from __future__ import annotations

import sys
import types


class _Console:
    """Records what the workbench reported, and at what level.

    The level carries the refusal/failure distinction, so the tests check it.
    """

    def __init__(self):
        self.messages = []
        self.warnings = []
        self.errors = []

    def PrintMessage(self, text):
        self.messages.append(text)

    def PrintWarning(self, text):
        self.warnings.append(text)

    def PrintError(self, text):
        self.errors.append(text)

    def clear(self):
        self.messages.clear()
        self.warnings.clear()
        self.errors.clear()

    def all(self):
        return self.messages + self.warnings + self.errors


class _MeshObject:
    """Stands in for a ``Mesh::Feature`` document object."""

    def __init__(self, name):
        self.Name = name
        self.Mesh = None


class _Document:
    def __init__(self, name="Unnamed"):
        self.Name = name
        self.Objects = []
        self.recomputed = 0

    def addObject(self, kind, name):
        obj = _MeshObject(name)
        obj.TypeId = kind
        self.Objects.append(obj)
        return obj

    def recompute(self):
        self.recomputed += 1


class _Selection:
    def __init__(self):
        self._selected = []

    def getSelection(self):
        return list(self._selected)

    def set(self, objects):
        self._selected = list(objects)

    def clearSelection(self):
        self._selected = []


class _Workbench:
    """The base FreeCAD workbenches derive from."""

    MenuText = ""
    ToolTip = ""

    def appendToolbar(self, name, commands):
        self.toolbar = (name, list(commands))

    def appendMenu(self, name, commands):
        self.menu = (name, list(commands))


class _Mesh:
    """A mesh that really reads and writes OBJ."""

    def __init__(self, source=None):
        self.Points = []
        self.Facets = []
        if isinstance(source, str):
            self._read_obj(source)
        elif isinstance(source, tuple) and len(source) == 2:
            # FreeCAD's `Shape.tessellate` returns (points, facets).
            self.Points = [tuple(p) for p in source[0]]
            self.Facets = [list(f) for f in source[1]]

    @property
    def CountFacets(self):
        return len(self.Facets)

    @property
    def CountPoints(self):
        return len(self.Points)

    def addMesh(self, other):
        offset = len(self.Points)
        self.Points.extend(other.Points)
        self.Facets.extend([[i + offset for i in f] for f in other.Facets])

    def write(self, path):
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("# written by the FreeCAD stub\n")
            handle.write("o freecad_selection\n")
            for p in self.Points:
                handle.write(f"v {p[0]} {p[1]} {p[2]}\n")
            for facet in self.Facets:
                corners = " ".join(str(i + 1) for i in facet)
                handle.write(f"f {corners}\n")

    def _read_obj(self, path):
        with open(path, encoding="utf-8") as handle:
            for line in handle:
                parts = line.split("#")[0].split()
                if not parts:
                    continue
                if parts[0] == "v":
                    self.Points.append(
                        (float(parts[1]), float(parts[2]), float(parts[3]))
                    )
                elif parts[0] == "f":
                    self.Facets.append([int(c.split("/")[0]) - 1 for c in parts[1:]])


class _Shape:
    """A shape that tessellates into the mesh it was built from."""

    def __init__(self, points, facets):
        self._points = points
        self._facets = facets

    def tessellate(self, deviation):
        # The deviation is recorded rather than honoured: this stub is testing
        # the workbench's plumbing, not FreeCAD's tessellator.
        self.last_deviation = deviation
        return (self._points, self._facets)


class _ShapeObject:
    """A document object carrying a Shape, as a Part feature does."""

    def __init__(self, name, points, facets):
        self.Name = name
        self.Shape = _Shape(points, facets)


class _FileDialog:
    """A file dialog that answers with whatever the test queued."""

    queued = []

    @staticmethod
    def getSaveFileName(parent, title, directory, filter):
        if _FileDialog.queued:
            return (_FileDialog.queued.pop(0), filter)
        # An empty string is what FreeCAD returns when the user cancels, and
        # the workbench must handle that.
        return ("", filter)


def install():
    """Put the stubs on ``sys.modules`` and return them."""
    console = _Console()

    freecad = types.ModuleType("FreeCAD")
    freecad.Console = console
    freecad.ActiveDocument = _Document()

    gui = types.ModuleType("FreeCADGui")
    gui.Workbench = _Workbench
    gui.Selection = _Selection()
    gui.workbenches = []
    gui.commands = {}

    def add_workbench(workbench):
        gui.workbenches.append(workbench)

    def add_command(name, command):
        gui.commands[name] = command

    gui.addWorkbench = add_workbench
    gui.addCommand = add_command

    mesh_module = types.ModuleType("Mesh")
    mesh_module.Mesh = _Mesh

    part_module = types.ModuleType("Part")

    pyside = types.ModuleType("PySide")
    qtgui = types.ModuleType("PySide.QtGui")
    qtgui.QFileDialog = _FileDialog
    pyside.QtGui = qtgui

    sys.modules["FreeCAD"] = freecad
    sys.modules["FreeCADGui"] = gui
    sys.modules["Mesh"] = mesh_module
    sys.modules["Part"] = part_module
    sys.modules["PySide"] = pyside
    sys.modules["PySide.QtGui"] = qtgui

    return types.SimpleNamespace(
        FreeCAD=freecad,
        FreeCADGui=gui,
        Mesh=mesh_module,
        console=console,
        dialog=_FileDialog,
        ShapeObject=_ShapeObject,
    )

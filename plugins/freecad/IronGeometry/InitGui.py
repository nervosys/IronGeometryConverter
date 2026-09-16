"""IronGeometry workbench for FreeCAD.

What it adds
------------
FreeCAD already has an OpenCASCADE kernel and reads STEP better than this engine
does. What it does not have is a fast route *out* to the runtime and simulation
formats — glTF, USD, tiled archives — with the units and handedness converted
properly, nor a differentiable optimiser over its meshes. That is what this
workbench is for, and it is deliberately not a second CAD kernel.

Installation
------------
Copy this directory into FreeCAD's ``Mod`` folder::

    ~/.local/share/FreeCAD/Mod/IronGeometry       (Linux)
    %APPDATA%/FreeCAD/Mod/IronGeometry            (Windows)

Then pick "IronGeometry" from the workbench selector. The engine's shared
library must be findable: set ``IRONGEOMETRY_LIB``, or place it beside
``irongeometry/__init__.py``.
"""

import os
import sys

import FreeCAD
import FreeCADGui

# The shared binding, so FreeCAD, Blender and Isaac Sim use one copy.
_HERE = os.path.dirname(os.path.abspath(__file__))
_BINDING = os.path.abspath(os.path.join(_HERE, "..", "..", "python"))
if os.path.isdir(_BINDING) and _BINDING not in sys.path:
    sys.path.insert(0, _BINDING)


class IronGeometryWorkbench(FreeCADGui.Workbench):
    """The workbench definition FreeCAD loads."""

    MenuText = "IronGeometry"
    ToolTip = "Differentiable geometry: runtime export, repair, measurement and shape optimisation"
    Icon = os.path.join(_HERE, "icons", "irongeometry.svg")

    def Initialize(self):
        # Imported here rather than at module scope: FreeCAD imports InitGui at
        # startup for every workbench, and a failure at that point disables the
        # whole workbench list rather than just this one.
        from irongeometry_freecad import commands

        commands.register()
        toolbar = [
            "IronGeometry_Export",
            "IronGeometry_Repair",
            "IronGeometry_Measure",
            "IronGeometry_Optimize",
            "IronGeometry_Tile",
        ]
        self.appendToolbar("IronGeometry", toolbar)
        self.appendMenu("IronGeometry", toolbar)

        try:
            import irongeometry

            FreeCAD.Console.PrintMessage(f"IronGeometry {irongeometry.version()} ready\n")
        except Exception as e:  # noqa: BLE001 — must not prevent the workbench loading
            FreeCAD.Console.PrintWarning(
                f"IronGeometry: the engine library could not be loaded ({e}).\n"
                "Build it with `cargo build --release -p iron-ffi` and set IRONGEOMETRY_LIB.\n"
            )

    def GetClassName(self):
        return "Gui::PythonWorkbench"


FreeCADGui.addWorkbench(IronGeometryWorkbench())

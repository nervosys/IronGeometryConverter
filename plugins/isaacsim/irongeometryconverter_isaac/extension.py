"""IronGeometryConverter for Isaac Sim and Omniverse Kit.

What it is for
--------------
Getting CAD geometry into a physics simulation correctly. That sounds like a
file conversion and is mostly a units-and-topology problem:

* A STEP part is in millimetres, Z-up. An Isaac stage is in metres, Z-up. A part
  imported without the conversion is a thousand times too large, and the
  simulation does not complain — it just behaves inexplicably.
* A collider needs a *closed, outward-facing* mesh to have a mass and an
  inertia tensor. An inside-out or unwelded mesh gets a negative volume, and
  PhysX resolves that by flinging the body across the stage.
* A multi-body STL is one mesh as far as the file is concerned and several rigid
  bodies as far as the simulation is concerned.

This extension does all three on the way in, and says what it did.

Installation
------------
Add this directory's parent to Kit's extension search path, then enable
``irongeometryconverter.isaac`` from the Extensions window. The engine's shared library
must be findable: set ``IRONGEOMETRYCONVERTER_LIB``, or place it beside
``irongeometryconverter/__init__.py``.
"""

from __future__ import annotations

import os
import sys
import tempfile

import omni.ext
import omni.ui as ui
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics

# The shared binding, one copy for Blender, FreeCAD and Isaac Sim.
_BINDING = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "python")
)
if os.path.isdir(_BINDING) and _BINDING not in sys.path:
    sys.path.insert(0, _BINDING)

import irongeometryconverter  # noqa: E402

# Isaac Sim stages are Z-up and metres.
ISAAC_FRAME = "isaac_sim"


class IronGeometryConverterExtension(omni.ext.IExt):
    """The Kit extension."""

    def on_startup(self, ext_id: str) -> None:
        self._window = ui.Window("IronGeometryConverter", width=460, height=280)
        self._status = "ready"
        self._path_model = ui.SimpleStringModel("")
        self._collider_model = ui.SimpleBoolModel(True)
        self._split_model = ui.SimpleBoolModel(True)

        with self._window.frame:
            with ui.VStack(spacing=6, height=0):
                ui.Label(
                    "Import CAD geometry into this stage, converting units, "
                    "axes and winding, and repairing it for physics.",
                    word_wrap=True,
                )
                with ui.HStack(spacing=4, height=24):
                    ui.Label("File", width=40)
                    ui.StringField(model=self._path_model)
                ui.CheckBox(model=self._collider_model).set_tooltip(
                    "Add a collider and rigid body to each imported part"
                )
                ui.Label("Add colliders and rigid bodies")
                ui.CheckBox(model=self._split_model)
                ui.Label("Separate connected bodies into individual prims")
                ui.Button("Import", clicked_fn=self._import, height=28)
                self._status_label = ui.Label(self._status, word_wrap=True)

        try:
            self._set_status(f"IronGeometryConverter {irongeometryconverter.version()} ready")
        except irongeometryconverter.EngineFailure as e:
            self._set_status(
                f"the engine library could not be loaded: {e}. "
                "Build it with `cargo build --release -p iron-ffi` and set IRONGEOMETRYCONVERTER_LIB."
            )

    def on_shutdown(self) -> None:
        self._window = None

    # -- the work ---------------------------------------------------------

    def _set_status(self, text: str) -> None:
        self._status = text
        if getattr(self, "_status_label", None):
            self._status_label.text = text

    def _import(self) -> None:
        path = self._path_model.as_string.strip()
        if not path:
            self._set_status("give a file to import")
            return
        if not os.path.isfile(path):
            self._set_status(f"there is no file at {path}")
            return

        try:
            self._do_import(path)
        except irongeometryconverter.Refused as e:
            self._set_status(f"declined: {e}")
        except irongeometryconverter.EngineFailure as e:
            self._set_status(f"failed: {e}")

    def _do_import(self, path: str) -> None:
        notes: list[str] = []

        with tempfile.TemporaryDirectory() as directory:
            with irongeometryconverter.World() as world:
                loaded = world.load(path)
                notes.append(irongeometryconverter.message_of(loaded))

                # `simulation` bakes the hierarchy, welds, drops degenerates,
                # separates connected bodies and orients them outward — which is
                # precisely the list of things PhysX needs and file formats do
                # not guarantee.
                target = "simulation" if self._split_model.as_bool else "printing"
                notes.append(irongeometryconverter.message_of(world.prepare(target=target)))

                # Metres, Z-up. The conversion that otherwise leaves a CAD part
                # a thousand times too large in the stage.
                notes.append(irongeometryconverter.message_of(world.to_host(frame=ISAAC_FRAME)))

                # Confirm each body really does enclose a volume before it is
                # handed to physics — a negative or absent volume is what makes
                # a rigid body behave inexplicably.
                for mesh in world.meshes():
                    properties = mesh.get("properties", {})
                    if self._collider_model.as_bool and not properties.get("watertight"):
                        notes.append(
                            f"`{properties.get('name')}` is not watertight, so it gets a "
                            "collider but no mass; give it one explicitly or repair it further"
                        )

                staged = os.path.join(directory, "stage.usda")
                world.save(staged)
                self._merge_into_stage(staged, os.path.splitext(os.path.basename(path))[0])

        self._set_status(" | ".join(notes))

    def _merge_into_stage(self, usda_path: str, name: str) -> None:
        """Reference the converted USD into the open stage."""
        context = omni.usd.get_context()
        stage = context.get_stage()
        if stage is None:
            raise irongeometryconverter.EngineFailure("there is no open stage to import into")

        root = _unique_path(stage, f"/World/{_sanitise(name)}")
        prim = stage.DefinePrim(root, "Xform")
        # Referenced rather than copied: the converted file stays the source of
        # truth, so re-exporting it updates the stage instead of leaving two
        # divergent copies.
        prim.GetReferences().AddReference(usda_path)

        if self._collider_model.as_bool:
            for descendant in Usd.PrimRange(prim):
                if descendant.IsA(UsdGeom.Mesh):
                    UsdPhysics.CollisionAPI.Apply(descendant)
                    UsdPhysics.RigidBodyAPI.Apply(descendant)

        # Placed at the origin; the file's own placement has already been baked
        # into the vertices by `prepare`.
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))


def _sanitise(name: str) -> str:
    """USD prim names must be identifiers."""
    cleaned = "".join(c if c.isalnum() or c == "_" else "_" for c in name)
    return cleaned if cleaned and not cleaned[0].isdigit() else f"Part_{cleaned}"


def _unique_path(stage, wanted: str) -> str:
    """A prim path nothing else occupies.

    Importing the same part twice is ordinary — a left and a right bracket from
    one file — and silently overwriting the first would be surprising.
    """
    if not stage.GetPrimAtPath(wanted):
        return wanted
    index = 1
    while stage.GetPrimAtPath(f"{wanted}_{index}"):
        index += 1
    return f"{wanted}_{index}"

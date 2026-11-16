"""IronGeometryConverter for Blender.

Adds import and export entries for every format the engine supports, plus a
panel for the repair, measurement and optimisation operations.

Why an add-on rather than "just use Blender's importers"
--------------------------------------------------------
Blender reads several of these formats already, and for a glTF asset its own
importer is the better choice. What it does not do is the part this engine
exists for: read a STEP solid, recover the units the file declares, convert
Z-up millimetres into Blender's Z-up metres, repair the topology, and say what
each step cost. Blender's STL importer, in particular, assumes the numbers are
metres — which is why a 40 mm bracket arrives 40 m wide.

Installation
------------
Copy this directory into Blender's ``scripts/addons``, then enable
"IronGeometryConverter" in Preferences > Add-ons. The engine's shared library must be
findable: set ``IRONGEOMETRYCONVERTER_LIB``, or drop it beside ``irongeometryconverter/__init__.py``.
"""

from __future__ import annotations

import os
import sys
import tempfile

bl_info = {
    "name": "IronGeometryConverter",
    "author": "Nervosys",
    "version": (0, 1, 0),
    "blender": (3, 6, 0),
    "location": "File > Import/Export, and the IronGeometryConverter panel in the 3D view sidebar",
    "description": "Differentiable geometry: CAD-aware import/export, repair, measurement and shape optimisation",
    "category": "Import-Export",
}

import bpy  # noqa: E402  (Blender provides this; the import must follow bl_info)
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty  # noqa: E402
from bpy_extras.io_utils import ExportHelper, ImportHelper  # noqa: E402


# The shared binding lives one directory up, so a single copy serves Blender,
# FreeCAD and Isaac Sim rather than three near-identical ones drifting apart.
_BINDING = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "python")
if _BINDING not in sys.path:
    sys.path.insert(0, _BINDING)

import irongeometryconverter  # noqa: E402


# Blender is Z-up and metres, which is what the engine calls `blender`.
BLENDER_FRAME = "blender"

# Every extension the engine can read, for the file browser's filter.
IMPORT_FILTER = "*.stl;*.obj;*.ply;*.off;*.gltf;*.glb;*.step;*.stp;*.usda;*.usd;*.dxf;*.xyz;*.pcd;*.igx"


def _report(operator, world_call):
    """Run an engine call and turn its outcome into Blender's report channel.

    The engine's distinction between a refusal and a failure is preserved:
    a refusal is a warning the user can act on, a failure is an error.
    """
    try:
        return world_call()
    except irongeometryconverter.Refused as e:
        operator.report({"WARNING"}, str(e))
        return None
    except irongeometryconverter.EngineFailure as e:
        operator.report({"ERROR"}, str(e))
        return None


def _build_object(name: str, vertices, faces):
    """Create a Blender object from vertex and face lists."""
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.validate()
    mesh.update()

    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def _selected_as_obj(path: str) -> bool:
    """Write the selected objects to an OBJ the engine can read."""
    if not bpy.context.selected_objects:
        return False

    # Blender's own OBJ writer is used for the outbound leg: it already knows
    # about modifiers, instancing and the scene's evaluated state, and
    # duplicating that here would go wrong in exactly the cases that matter.
    if hasattr(bpy.ops.wm, "obj_export"):
        bpy.ops.wm.obj_export(filepath=path, export_selected_objects=True, export_materials=False)
    else:  # Blender 3.x
        bpy.ops.export_scene.obj(filepath=path, use_selection=True, use_materials=False)
    return True


class IRONGEOMETRYCONVERTER_OT_import(bpy.types.Operator, ImportHelper):
    """Import a file through IronGeometryConverter, honouring the units it declares"""

    bl_idname = "irongeometryconverter.import_file"
    bl_label = "Import via IronGeometryConverter"
    bl_options = {"REGISTER", "UNDO"}

    filename_ext = ".step"
    filter_glob: StringProperty(default=IMPORT_FILTER, options={"HIDDEN"})

    assume_frame: EnumProperty(
        name="Assume",
        description=(
            "The convention to assume for a format that declares none, such as STL. "
            "Ignored for a file that states its own units"
        ),
        items=[
            ("", "Let the file decide", "Use whatever the file declares; leave it alone if it declares nothing"),
            ("cad_mm", "CAD millimetres", "Z-up, millimetres — what most mechanical CAD exports"),
            ("gltf", "glTF metres", "Y-up, metres"),
            ("blender", "Blender metres", "Z-up, metres"),
            ("unreal", "Unreal centimetres", "Z-up, centimetres, left-handed"),
            ("isaac_sim", "Isaac Sim metres", "Z-up, metres"),
        ],
        default="",
    )

    repair: BoolProperty(
        name="Repair",
        description="Weld coincident vertices, drop degenerate faces and make the winding consistent",
        default=True,
    )

    def execute(self, context):
        with irongeometryconverter.World() as world:
            loaded = _report(
                self, lambda: world.load(self.filepath, assume_frame=self.assume_frame or None)
            )
            if loaded is None:
                return {"CANCELLED"}

            summary = irongeometryconverter.message_of(loaded)

            if self.repair:
                repaired = _report(self, lambda: world.prepare(target="simulation"))
                if repaired is not None:
                    summary += " | " + irongeometryconverter.message_of(repaired)

            # The conversion this add-on exists for: whatever the file's units
            # and axes were, express them in Blender's.
            _report(self, lambda: world.to_host(frame=BLENDER_FRAME))

            vertices, faces = world.to_host_mesh()

        if not vertices:
            self.report({"WARNING"}, "the file contained no mesh geometry")
            return {"CANCELLED"}

        name = os.path.splitext(os.path.basename(self.filepath))[0]
        obj = _build_object(name, vertices, faces)
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        context.view_layer.objects.active = obj

        self.report({"INFO"}, summary)
        return {"FINISHED"}


class IRONGEOMETRYCONVERTER_OT_export(bpy.types.Operator, ExportHelper):
    """Export the selection through IronGeometryConverter, converting units and handedness"""

    bl_idname = "irongeometryconverter.export_file"
    bl_label = "Export via IronGeometryConverter"

    filename_ext = ".step"
    filter_glob: StringProperty(default=IMPORT_FILTER, options={"HIDDEN"})

    target_frame: EnumProperty(
        name="For",
        description="Whose convention to write in",
        items=[
            ("cad_mm", "CAD millimetres", "Z-up, millimetres"),
            ("gltf", "glTF metres", "Y-up, metres — for the web and most renderers"),
            ("unreal", "Unreal centimetres", "Z-up, centimetres, left-handed"),
            ("unity", "Unity metres", "Y-up, metres, left-handed"),
            ("isaac_sim", "Isaac Sim metres", "Z-up, metres"),
            ("blender", "Blender metres", "Leave as Blender has it"),
        ],
        default="cad_mm",
    )

    prepare: EnumProperty(
        name="Prepare for",
        items=[
            ("faithful", "Nothing", "Write the geometry as it is"),
            ("printing", "3D printing", "Weld, repair and orient outward into a watertight solid"),
            ("rendering", "Rendering", "Triangulate and generate smooth normals"),
            ("simulation", "Simulation", "Bake transforms, repair, and separate the bodies"),
        ],
        default="faithful",
    )

    def execute(self, context):
        with tempfile.TemporaryDirectory() as directory:
            staged = os.path.join(directory, "selection.obj")
            if not _selected_as_obj(staged):
                self.report({"WARNING"}, "nothing is selected")
                return {"CANCELLED"}

            with irongeometryconverter.World() as world:
                # Blender's OBJ carries no units, so the frame is stated rather
                # than guessed — this is exactly the case `assume_frame` exists
                # for.
                if _report(self, lambda: world.load(staged, assume_frame=BLENDER_FRAME)) is None:
                    return {"CANCELLED"}

                if self.prepare != "faithful":
                    _report(self, lambda: world.prepare(target=self.prepare))

                _report(self, lambda: world.to_host(frame=self.target_frame))

                written = _report(self, lambda: world.save(self.filepath))
                if written is None:
                    return {"CANCELLED"}

        # The warnings say what the chosen format could not carry, which is the
        # thing a user most needs to know and least often gets told.
        message = irongeometryconverter.message_of(written)
        self.report({"WARNING"} if "lost in conversion" in message else {"INFO"}, message)
        return {"FINISHED"}


class IRONGEOMETRYCONVERTER_OT_inspect(bpy.types.Operator):
    """Report the active object's topology, and what would repair it"""

    bl_idname = "irongeometryconverter.inspect"
    bl_label = "Inspect topology"

    def execute(self, context):
        with tempfile.TemporaryDirectory() as directory:
            staged = os.path.join(directory, "selection.obj")
            if not _selected_as_obj(staged):
                self.report({"WARNING"}, "nothing is selected")
                return {"CANCELLED"}

            with irongeometryconverter.World() as world:
                if _report(self, lambda: world.load(staged, assume_frame=BLENDER_FRAME)) is None:
                    return {"CANCELLED"}
                ids = world.mesh_ids()
                if not ids:
                    self.report({"WARNING"}, "the selection contains no mesh")
                    return {"CANCELLED"}

                report = _report(self, lambda: world.inspect_mesh(mesh=ids[0]))
                measured = _report(self, lambda: world.measure(mesh=ids[0]))

        if report is None:
            return {"CANCELLED"}

        self.report({"INFO"}, irongeometryconverter.message_of(report))
        if measured is not None:
            print("IronGeometryConverter:", irongeometryconverter.message_of(measured))
        return {"FINISHED"}


class IRONGEOMETRYCONVERTER_OT_optimize(bpy.types.Operator):
    """Reshape the active object by gradient descent, and replace it"""

    bl_idname = "irongeometryconverter.optimize"
    bl_label = "Optimise shape"
    bl_options = {"REGISTER", "UNDO"}

    smoothness: FloatProperty(name="Smoothness", default=1.0, min=0.0)
    even_edges: FloatProperty(name="Even edges", default=0.0, min=0.0)
    hold_volume: FloatProperty(
        name="Hold volume",
        description="Weight on preserving the starting volume; stops the mesh shrinking",
        default=10.0,
        min=0.0,
    )
    iterations: IntProperty(name="Iterations", default=100, min=1, max=500)

    def execute(self, context):
        with tempfile.TemporaryDirectory() as directory:
            staged = os.path.join(directory, "selection.obj")
            if not _selected_as_obj(staged):
                self.report({"WARNING"}, "nothing is selected")
                return {"CANCELLED"}

            with irongeometryconverter.World() as world:
                if _report(self, lambda: world.load(staged, assume_frame=BLENDER_FRAME)) is None:
                    return {"CANCELLED"}
                ids = world.mesh_ids()
                if not ids:
                    self.report({"WARNING"}, "the selection contains no mesh")
                    return {"CANCELLED"}

                result = _report(
                    self,
                    lambda: world.optimize(
                        mesh=ids[0],
                        smoothness=self.smoothness,
                        even_edges=self.even_edges,
                        hold_volume=self.hold_volume,
                        iterations=self.iterations,
                    ),
                )
                if result is None:
                    return {"CANCELLED"}
                vertices, faces = world.to_host_mesh()

        name = (context.active_object.name if context.active_object else "optimised") + "_optimised"
        _build_object(name, vertices, faces)
        self.report({"INFO"}, irongeometryconverter.message_of(result))
        return {"FINISHED"}


class IRONGEOMETRYCONVERTER_PT_panel(bpy.types.Panel):
    """The sidebar panel."""

    bl_label = "IronGeometryConverter"
    bl_idname = "IRONGEOMETRYCONVERTER_PT_panel"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "IronGeometryConverter"

    def draw(self, context):
        layout = self.layout
        layout.operator(IRONGEOMETRYCONVERTER_OT_import.bl_idname, icon="IMPORT")
        layout.operator(IRONGEOMETRYCONVERTER_OT_export.bl_idname, icon="EXPORT")
        layout.separator()
        layout.operator(IRONGEOMETRYCONVERTER_OT_inspect.bl_idname, icon="INFO")
        layout.operator(IRONGEOMETRYCONVERTER_OT_optimize.bl_idname, icon="MOD_SMOOTH")

        try:
            layout.label(text=f"engine {irongeometryconverter.version()}")
        except irongeometryconverter.EngineFailure:
            # Shown in the panel rather than raised, so an unconfigured install
            # says what is wrong instead of failing at the first click.
            layout.label(text="library not found", icon="ERROR")
            layout.label(text="set IRONGEOMETRYCONVERTER_LIB")


def _menu_import(self, context):
    self.layout.operator(IRONGEOMETRYCONVERTER_OT_import.bl_idname, text="IronGeometryConverter (CAD, USD, glTF, ...)")


def _menu_export(self, context):
    self.layout.operator(IRONGEOMETRYCONVERTER_OT_export.bl_idname, text="IronGeometryConverter (CAD, USD, glTF, ...)")


_CLASSES = (
    IRONGEOMETRYCONVERTER_OT_import,
    IRONGEOMETRYCONVERTER_OT_export,
    IRONGEOMETRYCONVERTER_OT_inspect,
    IRONGEOMETRYCONVERTER_OT_optimize,
    IRONGEOMETRYCONVERTER_PT_panel,
)


def register():
    for cls in _CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.TOPBAR_MT_file_import.append(_menu_import)
    bpy.types.TOPBAR_MT_file_export.append(_menu_export)


def unregister():
    bpy.types.TOPBAR_MT_file_export.remove(_menu_export)
    bpy.types.TOPBAR_MT_file_import.remove(_menu_import)
    for cls in reversed(_CLASSES):
        bpy.utils.unregister_class(cls)

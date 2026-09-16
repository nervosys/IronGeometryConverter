"""A stub of the Blender API, enough to run the add-on for real.

Why stub rather than mock
-------------------------
A mock that records calls proves the add-on *called* something. It does not
prove the add-on works, because the interesting failures are in the data:
geometry handed to ``from_pydata`` with the wrong winding, an OBJ written with
no units and then read back at a thousand times its size, an operator that
declares a property it never reads.

So these stubs behave. ``obj_export`` writes a real OBJ file that the real
engine then reads; ``from_pydata`` keeps the vertices and faces so a test can
measure what actually arrived. The add-on runs unmodified, against the real
engine, and the only thing missing is Blender's own UI.

What this cannot catch
----------------------
Anything that depends on Blender's real behaviour: whether an ``EnumProperty``
with these exact items renders, whether the operator's ``bl_idname`` collides
with another add-on, whether ``TOPBAR_MT_file_import`` is still the right menu
in the installed version. Those need Blender.
"""

from __future__ import annotations

import sys
import types


# --- property descriptors -------------------------------------------------
#
# Blender's property functions return descriptors that its RNA system turns
# into instance attributes. Here they become plain defaults, so an operator
# reading `self.assume_frame` gets the declared default rather than an error —
# which is what exercises the add-on's own default-handling code.


def _property(default=None, **kwargs):
    return default


def StringProperty(default="", **kwargs):
    return default


def BoolProperty(default=False, **kwargs):
    return default


def IntProperty(default=0, **kwargs):
    return default


def FloatProperty(default=0.0, **kwargs):
    return default


def EnumProperty(items=(), default=None, **kwargs):
    if default is not None:
        return default
    # Blender defaults an enum to its first item.
    return items[0][0] if items else ""


class _Registry:
    """Records what the add-on registered, so a test can check it."""

    def __init__(self):
        self.classes = []

    def register_class(self, cls):
        if cls in self.classes:
            raise RuntimeError(f"{cls.__name__} registered twice")
        self.classes.append(cls)

    def unregister_class(self, cls):
        if cls not in self.classes:
            raise RuntimeError(f"{cls.__name__} was not registered")
        self.classes.remove(cls)


class _Menu:
    """A stand-in for Blender's menu classes."""

    def __init__(self, name):
        self.name = name
        self.entries = []

    def append(self, fn):
        self.entries.append(fn)

    def remove(self, fn):
        self.entries.remove(fn)


class _Mesh:
    def __init__(self, name):
        self.name = name
        self.vertices = []
        self.faces = []
        self.validated = False

    def from_pydata(self, vertices, edges, faces):
        self.vertices = [tuple(v) for v in vertices]
        self.faces = [list(f) for f in faces]

    def validate(self):
        # Blender returns True when it *changed* something to make the mesh
        # valid. Indices out of range are the failure that matters here.
        self.validated = True
        for face in self.faces:
            for index in face:
                if index < 0 or index >= len(self.vertices):
                    raise AssertionError(
                        f"face index {index} is outside {len(self.vertices)} vertices"
                    )
        return False

    def update(self):
        pass


class _Object:
    def __init__(self, name, data):
        self.name = name
        self.data = data
        self.selected = False

    def select_set(self, value):
        self.selected = bool(value)


class _Collection:
    def __init__(self):
        self.objects = _ObjectList()


class _ObjectList(list):
    def link(self, obj):
        self.append(obj)


class _Data:
    def __init__(self):
        self.meshes = _Factory(_Mesh)
        self.objects = _ObjectFactory()


class _Factory:
    def __init__(self, kind):
        self.kind = kind
        self.created = []

    def new(self, name):
        made = self.kind(name)
        self.created.append(made)
        return made


class _ObjectFactory:
    def __init__(self):
        self.created = []

    def new(self, name, data):
        made = _Object(name, data)
        self.created.append(made)
        return made


class _ViewLayer:
    def __init__(self):
        self.objects = types.SimpleNamespace(active=None)


class _Context:
    def __init__(self):
        self.collection = _Collection()
        self.view_layer = _ViewLayer()
        self.selected_objects = []
        self.active_object = None


class _Ops:
    """Blender's operator namespace.

    ``obj_export`` writes a genuine OBJ from whatever the test put in
    ``context.selected_objects``, because the add-on's export path depends on
    that file actually existing and containing the right geometry.
    """

    def __init__(self, context):
        self._context = context
        self.wm = types.SimpleNamespace(obj_export=self._obj_export)
        self.export_scene = types.SimpleNamespace(obj=self._obj_export_legacy)
        self.object = types.SimpleNamespace(select_all=self._select_all)

    def _select_all(self, action="SELECT"):
        for obj in self._context.collection.objects:
            obj.select_set(action == "SELECT")

    def _obj_export(self, filepath=None, **kwargs):
        self._write_obj(filepath)

    def _obj_export_legacy(self, filepath=None, **kwargs):
        self._write_obj(filepath)

    def _write_obj(self, path):
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("# written by the Blender stub\n")
            base = 1
            for obj in self._context.selected_objects:
                mesh = obj.data
                handle.write(f"o {obj.name}\n")
                for v in mesh.vertices:
                    handle.write(f"v {v[0]} {v[1]} {v[2]}\n")
                for face in mesh.faces:
                    corners = " ".join(str(base + i) for i in face)
                    handle.write(f"f {corners}\n")
                base += len(mesh.vertices)


class _Operator:
    """The base every add-on operator derives from."""

    def __init__(self):
        self.reports = []

    def report(self, level, message):
        # Blender passes a set; the add-on's choice between WARNING and ERROR
        # carries the refusal/failure distinction, so it is recorded.
        self.reports.append((set(level), message))

    def last_report(self):
        return self.reports[-1] if self.reports else (set(), "")


class _Panel:
    pass


def install():
    """Put the stubs on ``sys.modules`` and return the context they share."""
    context = _Context()

    bpy = types.ModuleType("bpy")
    bpy.types = types.ModuleType("bpy.types")
    bpy.types.Operator = _Operator
    bpy.types.Panel = _Panel
    bpy.types.TOPBAR_MT_file_import = _Menu("import")
    bpy.types.TOPBAR_MT_file_export = _Menu("export")

    registry = _Registry()
    bpy.utils = types.SimpleNamespace(
        register_class=registry.register_class,
        unregister_class=registry.unregister_class,
    )
    bpy.registry = registry

    bpy.props = types.ModuleType("bpy.props")
    bpy.props.StringProperty = StringProperty
    bpy.props.BoolProperty = BoolProperty
    bpy.props.IntProperty = IntProperty
    bpy.props.FloatProperty = FloatProperty
    bpy.props.EnumProperty = EnumProperty

    bpy.data = _Data()
    bpy.context = context
    bpy.ops = _Ops(context)

    io_utils = types.ModuleType("bpy_extras.io_utils")

    class ImportHelper:
        filepath = ""

    class ExportHelper:
        filepath = ""

    io_utils.ImportHelper = ImportHelper
    io_utils.ExportHelper = ExportHelper

    bpy_extras = types.ModuleType("bpy_extras")
    bpy_extras.io_utils = io_utils

    sys.modules["bpy"] = bpy
    sys.modules["bpy.types"] = bpy.types
    sys.modules["bpy.props"] = bpy.props
    sys.modules["bpy_extras"] = bpy_extras
    sys.modules["bpy_extras.io_utils"] = io_utils

    return bpy

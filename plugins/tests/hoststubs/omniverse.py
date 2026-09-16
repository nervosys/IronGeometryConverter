"""A stub of Omniverse Kit and USD, enough to run the Isaac Sim extension.

The USD side is a real-enough prim tree: ``DefinePrim`` creates prims at paths,
``GetPrimAtPath`` finds them, and ``Usd.PrimRange`` walks them — because the
extension's collider pass depends on all three, and that pass is the part that
decides whether an imported part behaves in the simulation.
"""

from __future__ import annotations

import sys
import types


# --- omni.ui --------------------------------------------------------------
#
# A widget set that builds nothing but records what was asked for, so a test can
# check the panel was assembled and the callbacks are reachable.


class _Model:
    def __init__(self, value):
        self._value = value

    @property
    def as_string(self):
        return str(self._value)

    @property
    def as_bool(self):
        return bool(self._value)

    def set(self, value):
        self._value = value


class _Widget:
    def __init__(self, text="", **kwargs):
        # `omni.ui` widgets take their label positionally, so the stub must too
        # or every panel that builds a Label fails at startup.
        self.kwargs = kwargs
        self.text = text or kwargs.get("text", "")
        self.tooltip = ""

    def set_tooltip(self, text):
        self.tooltip = text

    def __enter__(self):
        return self

    def __exit__(self, *_):
        return False


class _Window(_Widget):
    def __init__(self, title, **kwargs):
        super().__init__(**kwargs)
        self.title = title
        self.frame = _Widget()


class _Button(_Widget):
    def __init__(self, text="", clicked_fn=None, **kwargs):
        super().__init__(text, **kwargs)
        self.clicked_fn = clicked_fn

    def click(self):
        if self.clicked_fn:
            self.clicked_fn()


# --- USD ------------------------------------------------------------------


class _Prim:
    def __init__(self, path, type_name, stage):
        self.path = path
        self.type_name = type_name
        self.stage = stage
        self.references = []
        self.applied = []

    def GetReferences(self):
        prim = self

        class _References:
            def AddReference(self, target):
                prim.references.append(target)

        return _References()

    def IsA(self, kind):
        return self.type_name == getattr(kind, "type_name", None)

    def GetPath(self):
        return self.path

    def __bool__(self):
        return True


class _Stage:
    def __init__(self):
        self.prims = {}

    def DefinePrim(self, path, type_name="Xform"):
        prim = _Prim(path, type_name, self)
        self.prims[path] = prim
        return prim

    def GetPrimAtPath(self, path):
        return self.prims.get(path)


def install():
    """Put the stubs on ``sys.modules`` and return the pieces tests need."""
    stage = _Stage()

    # -- omni.ext ----------------------------------------------------------
    omni = types.ModuleType("omni")
    ext = types.ModuleType("omni.ext")

    class IExt:
        def on_startup(self, ext_id):
            pass

        def on_shutdown(self):
            pass

    ext.IExt = IExt

    # -- omni.ui -----------------------------------------------------------
    ui = types.ModuleType("omni.ui")
    ui.Window = _Window
    ui.VStack = _Widget
    ui.HStack = _Widget
    ui.Label = _Widget
    ui.StringField = _Widget
    ui.CheckBox = _Widget
    ui.Button = _Button
    ui.SimpleStringModel = _Model
    ui.SimpleBoolModel = _Model

    # -- omni.usd ----------------------------------------------------------
    usd_module = types.ModuleType("omni.usd")

    class _UsdContext:
        def get_stage(self):
            return stage

    usd_module.get_context = lambda: _UsdContext()

    omni.ext = ext
    omni.ui = ui
    omni.usd = usd_module

    # -- pxr ---------------------------------------------------------------
    pxr = types.ModuleType("pxr")

    gf = types.ModuleType("pxr.Gf")
    gf.Vec3d = lambda *a: tuple(a)

    usd = types.ModuleType("pxr.Usd")

    def prim_range(root):
        # Depth-first over everything under `root`, root included — which is
        # what `Usd.PrimRange` does and what the collider pass relies on.
        prefix = root.path
        return [
            prim
            for path, prim in root.stage.prims.items()
            if path == prefix or path.startswith(prefix + "/")
        ]

    usd.PrimRange = prim_range

    usd_geom = types.ModuleType("pxr.UsdGeom")

    class _Mesh:
        type_name = "Mesh"

    usd_geom.Mesh = _Mesh

    class _Xformable:
        def __init__(self, prim):
            self.prim = prim

        def AddTranslateOp(self):
            prim = self.prim

            class _Op:
                def Set(self, value):
                    prim.translate = value

            return _Op()

    usd_geom.Xformable = _Xformable

    usd_physics = types.ModuleType("pxr.UsdPhysics")

    def _applier(label):
        class _Api:
            @staticmethod
            def Apply(prim):
                prim.applied.append(label)

        return _Api

    usd_physics.CollisionAPI = _applier("collision")
    usd_physics.RigidBodyAPI = _applier("rigid_body")

    pxr.Gf = gf
    pxr.Usd = usd
    pxr.UsdGeom = usd_geom
    pxr.UsdPhysics = usd_physics

    for name, module in [
        ("omni", omni),
        ("omni.ext", ext),
        ("omni.ui", ui),
        ("omni.usd", usd_module),
        ("pxr", pxr),
        ("pxr.Gf", gf),
        ("pxr.Usd", usd),
        ("pxr.UsdGeom", usd_geom),
        ("pxr.UsdPhysics", usd_physics),
    ]:
        sys.modules[name] = module

    return types.SimpleNamespace(stage=stage, omni=omni, pxr=pxr)

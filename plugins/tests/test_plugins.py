"""Run each host plugin's real code against the real engine.

What this is for
----------------
The plugins cannot be tested inside Blender, FreeCAD or Isaac Sim without
installing them, so the next best thing is done here: the host APIs are stubbed
with implementations that *behave* — writing real OBJ files, keeping real
geometry, building a real prim tree — and the plugin code runs unmodified with
the genuine engine underneath.

That catches the failures that actually happen in a plugin: a wrong engine
operation name, an argument the ontology does not accept, geometry handed over
with the wrong units, a registration that raises, an error path that reports
success. What it cannot catch is anything depending on the host's real
behaviour; see each stub module for the specific limits.

Run it with:

    IRONGEOMETRYCONVERTER_LIB=/path/to/libirongeometryconverter.so python -m unittest discover plugins/tests
"""

from __future__ import annotations

import importlib
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGINS = os.path.dirname(HERE)

# The shared Python binding, and the stubs.
for path in (os.path.join(PLUGINS, "python"), HERE):
    if path not in sys.path:
        sys.path.insert(0, path)

import irongeometryconverter  # noqa: E402
from hoststubs import blender as blender_stub  # noqa: E402
from hoststubs import freecad as freecad_stub  # noqa: E402
from hoststubs import omniverse as omniverse_stub  # noqa: E402


def engine_available() -> bool:
    try:
        irongeometryconverter.version()
        return True
    except irongeometryconverter.EngineFailure:
        return False


needs_engine = unittest.skipUnless(
    engine_available(),
    "the IronGeometryConverter library is not loadable; build it with "
    "`cargo build --release -p iron-ffi` and set IRONGEOMETRYCONVERTER_LIB",
)


def _forget(prefix: str) -> None:
    """Drop imported plugin modules, so each test imports them freshly."""
    for name in [n for n in sys.modules if n.startswith(prefix)]:
        del sys.modules[name]


def _cube(size: float = 10.0):
    """A closed cube, as vertices and quad-free triangles."""
    h = size / 2.0
    vertices = [
        (-h, -h, -h), (h, -h, -h), (h, h, -h), (-h, h, -h),
        (-h, -h, h), (h, -h, h), (h, h, h), (-h, h, h),
    ]
    faces = [
        [0, 3, 2], [0, 2, 1], [4, 5, 6], [4, 6, 7],
        [0, 1, 5], [0, 5, 4], [3, 7, 6], [3, 6, 2],
        [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ]
    return vertices, faces


# ---------------------------------------------------------------- Blender


@needs_engine
class BlenderAddon(unittest.TestCase):
    def setUp(self):
        _forget("irongeometryconverter_blender")
        self.bpy = blender_stub.install()
        sys.path.insert(0, os.path.join(PLUGINS, "blender"))
        self.addon = importlib.import_module("irongeometryconverter_blender")
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

    def _select_a_cube(self):
        vertices, faces = _cube(10.0)
        mesh = self.bpy.data.meshes.new("cube")
        mesh.from_pydata(vertices, [], faces)
        obj = self.bpy.data.objects.new("cube", mesh)
        self.bpy.context.collection.objects.link(obj)
        self.bpy.context.selected_objects = [obj]
        self.bpy.context.active_object = obj
        return obj

    def test_registration_is_symmetric(self):
        self.addon.register()
        registered = list(self.bpy.registry.classes)
        self.assertGreaterEqual(len(registered), 5)
        # The menu entries must come back off, or a disabled add-on leaves a
        # dead menu item behind.
        self.assertEqual(len(self.bpy.types.TOPBAR_MT_file_import.entries), 1)

        self.addon.unregister()
        self.assertEqual(self.bpy.registry.classes, [])
        self.assertEqual(self.bpy.types.TOPBAR_MT_file_import.entries, [])

    def test_every_operator_declares_an_id_and_a_label(self):
        self.addon.register()
        self.addCleanup(self.addon.unregister)

        operators = [
            cls
            for cls in self.bpy.registry.classes
            if issubclass(cls, self.bpy.types.Operator)
        ]
        self.assertGreaterEqual(len(operators), 4)
        for cls in operators:
            # Blender requires an operator id of the form `category.action`,
            # and rejects the class at registration otherwise.
            self.assertTrue(cls.bl_idname.startswith("irongeometryconverter."), cls.bl_idname)
            self.assertIn(".", cls.bl_idname)
            self.assertTrue(cls.bl_label, cls.bl_idname)

    def test_import_converts_units_into_blender_metres(self):
        # A STEP file in millimetres must arrive in Blender as metres. This is
        # the conversion the add-on exists for, and the one Blender's own STL
        # importer gets wrong.
        source = os.path.join(self.temp.name, "part.step")
        with irongeometryconverter.World() as world:
            world.add_primitive(shape="box", size=[1000.0, 2000.0, 3000.0])
            world.save(source)

        operator = self.addon.IRONGEOMETRYCONVERTER_OT_import()
        operator.filepath = source
        operator.assume_frame = ""
        operator.repair = True

        result = operator.execute(self.bpy.context)

        self.assertEqual(result, {"FINISHED"}, operator.last_report()[1])
        created = self.bpy.data.meshes.created[-1]
        self.assertTrue(created.vertices, "no geometry reached Blender")

        # 1000 x 2000 x 3000 mm is 1 x 2 x 3 m.
        spans = [
            max(v[axis] for v in created.vertices) - min(v[axis] for v in created.vertices)
            for axis in range(3)
        ]
        for got, want in zip(sorted(spans), [1.0, 2.0, 3.0]):
            self.assertAlmostEqual(got, want, places=6, msg=f"spans {spans}")

    def test_export_reports_what_the_format_could_not_carry(self):
        self._select_a_cube()
        destination = os.path.join(self.temp.name, "out.stl")

        operator = self.addon.IRONGEOMETRYCONVERTER_OT_export()
        operator.filepath = destination
        operator.target_frame = "cad_mm"
        operator.prepare = "printing"

        result = operator.execute(self.bpy.context)

        self.assertEqual(result, {"FINISHED"}, operator.last_report()[1])
        self.assertTrue(os.path.isfile(destination))
        level, message = operator.last_report()
        # STL carries no units, and the add-on must say so rather than leave the
        # user to discover it downstream.
        self.assertIn("WARNING", level)
        self.assertIn("lost in conversion", message)

    def test_export_with_nothing_selected_is_a_warning_not_a_crash(self):
        self.bpy.context.selected_objects = []
        operator = self.addon.IRONGEOMETRYCONVERTER_OT_export()
        operator.filepath = os.path.join(self.temp.name, "nothing.stl")
        operator.target_frame = "cad_mm"
        operator.prepare = "faithful"

        self.assertEqual(operator.execute(self.bpy.context), {"CANCELLED"})
        self.assertIn("WARNING", operator.last_report()[0])

    def test_importing_a_missing_file_is_reported_not_raised(self):
        operator = self.addon.IRONGEOMETRYCONVERTER_OT_import()
        operator.filepath = os.path.join(self.temp.name, "absent.step")
        operator.assume_frame = ""
        operator.repair = False

        self.assertEqual(operator.execute(self.bpy.context), {"CANCELLED"})
        self.assertTrue(operator.last_report()[1])

    def test_inspect_reports_topology(self):
        self._select_a_cube()
        operator = self.addon.IRONGEOMETRYCONVERTER_OT_inspect()

        self.assertEqual(operator.execute(self.bpy.context), {"FINISHED"})
        self.assertIn("watertight", operator.last_report()[1])

    def test_optimise_produces_a_new_object(self):
        self._select_a_cube()
        before = len(self.bpy.data.objects.created)

        operator = self.addon.IRONGEOMETRYCONVERTER_OT_optimize()
        operator.smoothness = 1.0
        operator.even_edges = 0.0
        operator.hold_volume = 10.0
        operator.iterations = 20

        result = operator.execute(self.bpy.context)

        self.assertEqual(result, {"FINISHED"}, operator.last_report()[1])
        self.assertEqual(len(self.bpy.data.objects.created), before + 1)
        self.assertIn("loss", operator.last_report()[1])


# ---------------------------------------------------------------- FreeCAD


@needs_engine
class FreeCadWorkbench(unittest.TestCase):
    def setUp(self):
        _forget("irongeometryconverter_freecad")
        _forget("InitGui")
        self.host = freecad_stub.install()
        sys.path.insert(0, os.path.join(PLUGINS, "freecad", "IronGeometryConverter"))
        self.commands = importlib.import_module("irongeometryconverter_freecad.commands")
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

    def _select_a_cube(self, size=10.0):
        vertices, faces = _cube(size)
        obj = self.host.ShapeObject("Box", vertices, faces)
        self.host.FreeCADGui.Selection.set([obj])
        return obj

    def test_the_workbench_itself_loads_and_registers(self):
        # `InitGui.py` is what FreeCAD runs at startup for every workbench, so a
        # failure there disables the whole workbench list rather than just this
        # one. It must import and register cleanly even before `Initialize`.
        import importlib.util

        path = os.path.join(PLUGINS, "freecad", "IronGeometryConverter", "InitGui.py")
        spec = importlib.util.spec_from_file_location("IronGeometryConverterInitGui", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)

        self.assertEqual(len(self.host.FreeCADGui.workbenches), 1)
        workbench = self.host.FreeCADGui.workbenches[0]
        self.assertEqual(workbench.MenuText, "IronGeometryConverter")
        self.assertTrue(workbench.ToolTip)
        self.assertEqual(workbench.GetClassName(), "Gui::PythonWorkbench")

        # And `Initialize` must wire up a toolbar naming only real commands.
        workbench.Initialize()
        _, toolbar = workbench.toolbar
        self.assertEqual(sorted(toolbar), sorted(self.host.FreeCADGui.commands))

    def test_every_command_registers_with_resources(self):
        self.commands.register()
        registered = self.host.FreeCADGui.commands
        self.assertEqual(len(registered), 5)
        for name, command in registered.items():
            self.assertTrue(name.startswith("IronGeometryConverter_"), name)
            resources = command.GetResources()
            for key in ("Pixmap", "MenuText", "ToolTip"):
                self.assertTrue(resources[key], f"{name} has no {key}")

    def test_measure_reports_the_right_volume_in_millimetres(self):
        # FreeCAD works in millimetres, so a 10 mm cube is 1000 mm^3. Getting
        # the frame wrong here is how a part comes back a billion times out.
        self._select_a_cube(10.0)
        self.host.console.clear()

        self.commands.Measure().Activated()

        reported = " ".join(self.host.console.all())
        self.assertIn("1000", reported, reported)
        self.assertIn("watertight", reported, reported)
        self.assertFalse(self.host.console.errors, self.host.console.errors)

    def test_export_writes_the_file_and_reports_it(self):
        self._select_a_cube()
        destination = os.path.join(self.temp.name, "part.glb")
        self.host.dialog.queued = [destination]
        self.host.console.clear()

        self.commands.Export().Activated()

        self.assertTrue(os.path.isfile(destination), self.host.console.all())
        self.assertFalse(self.host.console.errors, self.host.console.errors)

    def test_cancelling_the_dialog_does_nothing(self):
        self._select_a_cube()
        self.host.dialog.queued = []
        self.host.console.clear()

        self.commands.Export().Activated()

        # No file, no error: a cancelled dialog is not a failure.
        self.assertFalse(self.host.console.errors)

    def test_repair_adds_a_mesh_feature_to_the_document(self):
        self._select_a_cube()
        document = self.host.FreeCAD.ActiveDocument
        before = len(document.Objects)
        self.host.console.clear()

        self.commands.Repair().Activated()

        self.assertEqual(len(document.Objects), before + 1)
        self.assertEqual(document.Objects[-1].Name, "Repaired")
        self.assertGreater(document.Objects[-1].Mesh.CountFacets, 0)
        self.assertGreaterEqual(document.recomputed, 1)

    def test_optimise_adds_a_mesh_feature(self):
        self._select_a_cube()
        document = self.host.FreeCAD.ActiveDocument
        before = len(document.Objects)
        self.host.console.clear()

        self.commands.Optimize().Activated()

        self.assertEqual(len(document.Objects), before + 1)
        self.assertFalse(self.host.console.errors, self.host.console.errors)

    def test_an_empty_selection_warns_rather_than_failing(self):
        self.host.FreeCADGui.Selection.clearSelection()
        self.host.console.clear()

        self.commands.Measure().Activated()

        self.assertTrue(self.host.console.warnings)
        self.assertFalse(self.host.console.errors)

    def test_tiling_writes_an_archive(self):
        self._select_a_cube()
        destination = os.path.join(self.temp.name, "part.igx")
        self.host.dialog.queued = [destination]
        self.host.console.clear()

        self.commands.Tile().Activated()

        self.assertTrue(os.path.isfile(destination), self.host.console.all())
        self.assertIn("tile", " ".join(self.host.console.all()).lower())


# --------------------------------------------------------------- Isaac Sim


@needs_engine
class IsaacSimExtension(unittest.TestCase):
    def setUp(self):
        _forget("irongeometryconverter_isaac")
        self.host = omniverse_stub.install()
        sys.path.insert(0, os.path.join(PLUGINS, "isaacsim"))
        self.module = importlib.import_module("irongeometryconverter_isaac.extension")
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)

        self.extension = self.module.IronGeometryConverterExtension()
        self.extension.on_startup("irongeometryconverter.isaac")
        self.addCleanup(self.extension.on_shutdown)

    def _a_step_part(self, name="bracket.step"):
        path = os.path.join(self.temp.name, name)
        with irongeometryconverter.World() as world:
            # 100 x 50 x 25 mm.
            world.add_primitive(shape="box", size=[100.0, 50.0, 25.0])
            world.save(path)
        return path

    def test_startup_reports_the_engine_version(self):
        self.assertIn("IronGeometryConverter", self.extension._status)
        self.assertIn(irongeometryconverter.version(), self.extension._status)

    def test_import_converts_millimetres_to_metres_on_the_stage(self):
        source = self._a_step_part()
        self.extension._path_model.set(source)

        self.extension._import()

        status = self.extension._status
        self.assertNotIn("failed", status.lower(), status)
        self.assertIn("metre", status, status)

        # A prim was referenced into the stage.
        prims = self.host.stage.prims
        self.assertTrue(prims, "nothing was added to the stage")
        root = prims["/World/bracket"]
        self.assertEqual(len(root.references), 1)
        self.assertTrue(root.references[0].endswith(".usda"))

    def test_colliders_are_applied_when_asked(self):
        source = self._a_step_part()
        self.extension._path_model.set(source)
        self.extension._collider_model.set(True)

        self.extension._import()

        # The referenced file's own mesh prims are not in this stub's stage, so
        # the check is that the collider pass ran over the prim range without
        # raising — which is where a wrong pxr API call would surface.
        self.assertIn("/World/bracket", self.host.stage.prims)

    def test_importing_a_missing_file_is_reported(self):
        self.extension._path_model.set(os.path.join(self.temp.name, "absent.step"))
        self.extension._import()
        self.assertIn("no file", self.extension._status.lower())

    def test_an_empty_path_is_reported(self):
        self.extension._path_model.set("   ")
        self.extension._import()
        self.assertIn("give a file", self.extension._status.lower())

    def test_importing_twice_does_not_overwrite_the_first(self):
        # A left and a right bracket from one file is ordinary; silently
        # replacing the first would be surprising.
        source = self._a_step_part()
        self.extension._path_model.set(source)

        self.extension._import()
        self.extension._import()

        self.assertIn("/World/bracket", self.host.stage.prims)
        self.assertIn("/World/bracket_1", self.host.stage.prims)


class SharedBinding(unittest.TestCase):
    """The helpers every plugin depends on."""

    def test_message_of_survives_a_result_with_no_text(self):
        """The reason this helper exists rather than indexing in each plugin.

        ``result["content"][0]["text"]`` raises on all three of these, and it
        raises inside a host UI callback — where the user sees a traceback in a
        console they may not have open, instead of a status message.
        """
        self.assertEqual(
            irongeometryconverter.message_of({"content": [{"type": "text", "text": "hello"}]}),
            "hello",
        )
        # Empty content, missing content, and a non-text first block are all
        # legal results; none may raise.
        for result in ({"content": []}, {"status": "ok"}, {"content": [{"type": "image"}]}):
            message = irongeometryconverter.message_of(result)
            self.assertIsInstance(message, str)
            self.assertTrue(message, f"a message is always produced for {result}")

    @needs_engine
    def test_message_of_reads_a_real_engine_result(self):
        world = irongeometryconverter.World(sandboxed=True)
        created = world.call("add_primitive", shape="box", size=[2, 3, 4])
        self.assertIn("box", irongeometryconverter.message_of(created))

        quality = world.call("mesh_quality", mesh=created["produced"][0])
        self.assertIn("element", irongeometryconverter.message_of(quality))


def read_npy(path: str) -> tuple[str, tuple[int, ...], bytes]:
    """Parse a .npy file, without numpy.

    Deliberately hand-rolled. The point of writing .npy at all is that
    something other than the writer can read it, and a test that used numpy
    would be checking the engine against the same assumption twice — and would
    skip on any machine where numpy is not installed, which is most of the hosts
    these plugins run in.
    """
    with open(path, "rb") as handle:
        data = handle.read()

    assert data[:6] == b"\x93NUMPY", f"{path} is not a .npy file"
    assert data[6] == 1, f"{path} declares major version {data[6]}"
    header_length = int.from_bytes(data[8:10], "little")
    header = data[10 : 10 + header_length].decode("ascii")
    body = data[10 + header_length :]

    # The preamble must be 64-byte aligned, or a memory-mapped read is
    # misaligned for every consumer.
    assert (10 + header_length) % 64 == 0, f"{path} body starts at {10 + header_length}"

    descr = header.split("'descr':")[1].split("'")[1]
    shape_text = header.split("'shape':")[1].split("(")[1].split(")")[0]
    shape = tuple(int(n) for n in shape_text.replace(" ", "").split(",") if n)
    return descr, shape, body


@needs_engine
class Encodings(unittest.TestCase):
    """Geometry leaving the engine as arrays, through the same door a plugin uses.

    These run over the real library via the C ABI, so they cover the path a
    model-facing host actually takes: the ontology operation, the manifest that
    comes back as JSON, and the arrays that do not.
    """

    def setUp(self):
        self.directory = tempfile.mkdtemp(prefix="irongeometryconverter-encode-")

    def tearDown(self):
        import shutil

        shutil.rmtree(self.directory, ignore_errors=True)

    def test_surface_samples_arrive_as_readable_arrays(self):
        world = irongeometryconverter.World()
        created = world.call("add_primitive", shape="box", size=[40, 20, 10])
        mesh = created["produced"][0]

        result = world.call(
            "sample_surface",
            mesh=mesh,
            directory=self.directory,
            count=512,
            seed=7,
        )

        manifest_path = result["data"]["manifest"]
        self.assertTrue(os.path.exists(manifest_path), manifest_path)

        import json

        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)

        self.assertEqual(manifest["seed"], 7)
        by_name = {entry["name"]: entry for entry in manifest["arrays"]}
        self.assertEqual(sorted(by_name), ["normals", "points"])

        for name in ("points", "normals"):
            descr, shape, body = read_npy(os.path.join(self.directory, by_name[name]["path"]))
            self.assertEqual(descr, "<f4")
            self.assertEqual(shape, (512, 3))
            self.assertEqual(len(body), 512 * 3 * 4)
            self.assertEqual(shape, tuple(by_name[name]["shape"]))

    def test_the_manifest_carries_the_way_back_to_real_units(self):
        """The part a prediction needs and a bare array cannot supply."""
        world = irongeometryconverter.World()
        created = world.call("add_primitive", shape="box", size=[40, 20, 10])

        result = world.call(
            "sample_surface",
            mesh=created["produced"][0],
            directory=self.directory,
            count=64,
        )

        # The document is in millimetres and the longest half-extent is 20, so
        # one canonical unit is 20 mm. Without this number a predicted point is
        # a direction with no size.
        self.assertAlmostEqual(result["data"]["scale"], 20.0, places=6)
        self.assertEqual(list(result["data"]["center"]), [0.0, 0.0, 0.0])

    def test_the_same_seed_gives_the_same_bytes(self):
        """Reproducibility, checked where it matters: on disk."""
        world = irongeometryconverter.World()
        mesh = world.call("add_primitive", shape="sphere", size=[10, 10, 10])["produced"][0]

        first = os.path.join(self.directory, "a")
        second = os.path.join(self.directory, "b")
        for target in (first, second):
            world.call(
                "sample_surface", mesh=mesh, directory=target, count=256, seed=99
            )

        with open(os.path.join(first, "points.npy"), "rb") as handle:
            a = handle.read()
        with open(os.path.join(second, "points.npy"), "rb") as handle:
            b = handle.read()
        self.assertEqual(a, b)

    def test_a_distance_field_is_negative_inside(self):
        world = irongeometryconverter.World()
        mesh = world.call("add_primitive", shape="box", size=[10, 10, 10])["produced"][0]

        world.call(
            "distance_field",
            mesh=mesh,
            directory=self.directory,
            resolution=9,
            margin=0.0,
        )

        descr, shape, body = read_npy(os.path.join(self.directory, "signed_distance.npy"))
        self.assertEqual(descr, "<f4")
        self.assertEqual(shape, (9, 9, 9))

        import struct

        values = struct.unpack("<" + "f" * (9 * 9 * 9), body)
        # A cube fitted to its own canonical bounds has every cell centre
        # inside it.
        self.assertTrue(all(v < 0 for v in values), "a cell outside the cube")

        # The centre cell is the deepest point, one canonical unit in.
        centre = values[(4 * 9 + 4) * 9 + 4]
        self.assertAlmostEqual(centre, -1.0, places=5)

    def test_an_open_mesh_is_refused_for_a_signed_field_and_told_why(self):
        """The refusal an agent has to be able to act on."""
        world = irongeometryconverter.World()
        mesh = world.call("add_primitive", shape="plane", size=[10, 10, 10])["produced"][0]

        with self.assertRaises(irongeometryconverter.Refused) as caught:
            world.call(
                "distance_field", mesh=mesh, directory=self.directory, resolution=8
            )
        # Either the declared watertight precondition or the implementation's
        # own refusal is fine; what matters is that the reason names the
        # condition, so an agent knows to close the mesh or ask for an
        # unsigned field instead.
        reason = str(caught.exception).lower()
        self.assertTrue(
            any(word in reason for word in ("unsigned", "closed", "watertight")),
            reason,
        )

    def test_a_sandboxed_world_does_not_offer_the_encodings(self):
        """They write files, so a world with no filesystem must not advertise them."""
        world = irongeometryconverter.World(sandboxed=True)
        offered = world.operations()
        for name in ("sample_surface", "distance_field", "occupancy_field"):
            self.assertNotIn(name, offered)


if __name__ == "__main__":
    unittest.main(verbosity=2)

"""IronGeometryConverter — Python binding.

One binding, three hosts. Blender, FreeCAD and Isaac Sim are all Python
environments, and all three drive the engine through this module rather than
through bindings of their own.

Why it is this short
--------------------
The C ABI exposes five functions, and the interesting one takes a JSON request
and returns a JSON response. So this module binds five functions, and every
operation the engine offers — present and future — is reachable without
touching it again. A conventional binding would declare one signature per
operation and would fall behind the engine the first time someone added one.

Discovery
---------
``World.describe()`` returns the engine's own ontology: every operation, its
arguments with a JSON Schema, its preconditions, its effects and whether it can
be undone. That is what makes this usable from an agent and from a REPL
without documentation.

    >>> from irongeometryconverter import World
    >>> with World() as w:
    ...     w.add_primitive(shape="box", size=[10, 20, 30])   # doctest: +SKIP
    ...     print(w.measure(mesh=1)["data"]["volume"])        # doctest: +SKIP
    6000.0
"""

from __future__ import annotations

import ctypes
import json
import os
import platform
from typing import Any

__all__ = [
    "World",
    "IronError",
    "Refused",
    "EngineFailure",
    "library_path",
    "load_library",
    "message_of",
    "read_obj_flat",
]

_VERSION_REQUIRED = "0.1"


class IronError(Exception):
    """Base class for everything this module raises."""


class Refused(IronError):
    """The engine declined the request and said why.

    Recoverable: change the arguments and try again. This is the exception a
    caller should usually catch — it means the request was understood.
    """


class EngineFailure(IronError):
    """The engine broke, or the request never reached it.

    Not recoverable by changing arguments.
    """


def _library_name() -> str:
    system = platform.system()
    if system == "Windows":
        return "irongeometryconverter.dll"
    if system == "Darwin":
        return "libirongeometryconverter.dylib"
    return "libirongeometryconverter.so"


def library_path() -> str:
    """Where the shared library is expected to be.

    Searched in this order, so a developer build wins over an installed one and
    an explicit setting wins over both:

    1. ``$IRONGEOMETRYCONVERTER_LIB`` — a full path to the library.
    2. ``$IRONGEOMETRYCONVERTER_HOME/target/release`` — a checkout.
    3. ``$CARGO_TARGET_DIR/release`` — where cargo actually writes when a
       developer has redirected the build directory, which is common and
       otherwise makes a perfectly good local build invisible here.
    4. The checkout this file is part of, found by walking up to its ``target``.
    5. Next to this file, for a packaged plugin that ships the library.
    6. The system loader's own search path.
    """
    explicit = os.environ.get("IRONGEOMETRYCONVERTER_LIB")
    if explicit:
        return explicit

    name = _library_name()
    home = os.environ.get("IRONGEOMETRYCONVERTER_HOME")
    candidates = []
    if home:
        candidates += [
            os.path.join(home, "target", "release", name),
            os.path.join(home, "target", "debug", name),
        ]

    target_dir = os.environ.get("CARGO_TARGET_DIR")
    if target_dir:
        candidates += [
            os.path.join(target_dir, "release", name),
            os.path.join(target_dir, "debug", name),
        ]

    # This file sits at <repo>/plugins/python/irongeometryconverter/__init__.py, so the
    # checkout it belongs to is three directories up. Finding the library there
    # is what makes `python -m unittest discover plugins/tests` work in a fresh
    # clone with no environment set at all.
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, "..", "..", ".."))
    candidates += [
        os.path.join(repo, "target", "release", name),
        os.path.join(repo, "target", "debug", name),
    ]

    candidates.append(os.path.join(here, name))

    for candidate in candidates:
        if os.path.isfile(candidate):
            return candidate
    # Fall through to the loader's own search, which is what a system install
    # relies on.
    return name


_library = None


def load_library(path: str | None = None) -> ctypes.CDLL:
    """Load the shared library once and cache it.

    Loading twice in one process would give two sets of globals and two
    allocators, which is the sort of thing that works in testing and corrupts
    memory in production.
    """
    global _library
    if _library is not None and path is None:
        return _library

    resolved = path or library_path()
    try:
        library = ctypes.CDLL(resolved)
    except OSError as e:
        raise EngineFailure(
            f"could not load the IronGeometryConverter library from {resolved!r}: {e}\n"
            "Build it with `cargo build --release -p iron-ffi`, or set "
            "IRONGEOMETRYCONVERTER_LIB to the built library."
        ) from e

    library.iron_version.restype = ctypes.c_char_p
    library.iron_world_new.restype = ctypes.c_void_p
    library.iron_world_new_sandboxed.restype = ctypes.c_void_p
    library.iron_world_free.argtypes = [ctypes.c_void_p]
    library.iron_world_free.restype = None
    library.iron_string_free.argtypes = [ctypes.c_void_p]
    library.iron_string_free.restype = None
    # The result is declared void_p rather than c_char_p on purpose: ctypes
    # converts c_char_p to bytes and discards the pointer, which would leak
    # every string the engine returns.
    library.iron_call.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    library.iron_call.restype = ctypes.c_void_p
    library.iron_describe.argtypes = [ctypes.c_void_p]
    library.iron_describe.restype = ctypes.c_void_p

    version = library.iron_version().decode()
    if not version.startswith(_VERSION_REQUIRED):
        raise EngineFailure(
            f"this binding expects IronGeometryConverter {_VERSION_REQUIRED}.x, "
            f"but the library reports {version}"
        )

    if path is None:
        _library = library
    return library


class World:
    """A live document.

    Not thread-safe. One world per thread, or your own lock.

    Use it as a context manager, or call :meth:`close`. The underlying document
    is freed by Rust, so leaving it to the garbage collector is merely late,
    not wrong — but a host that opens one per import will notice.
    """

    def __init__(self, sandboxed: bool = False, library: ctypes.CDLL | None = None):
        self._library = library or load_library()
        self._handle = (
            self._library.iron_world_new_sandboxed()
            if sandboxed
            else self._library.iron_world_new()
        )
        if not self._handle:
            raise EngineFailure("the engine could not allocate a world")

    # -- lifetime ---------------------------------------------------------

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._library.iron_world_free(self._handle)
            self._handle = None

    def __enter__(self) -> "World":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            # Never raise from a finaliser; the interpreter may already be
            # tearing down and the exception would be unreportable anyway.
            pass

    # -- the one door -----------------------------------------------------

    def _take_string(self, pointer: int | None) -> str:
        """Read a string the engine returned, and free it."""
        if not pointer:
            raise EngineFailure("the engine returned no response")
        try:
            return ctypes.string_at(pointer).decode("utf-8", "replace")
        finally:
            self._library.iron_string_free(pointer)

    def request(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Send a raw request object and return the raw response."""
        if not self._handle:
            raise EngineFailure("this world has been closed")
        encoded = json.dumps(payload).encode("utf-8")
        return json.loads(self._take_string(self._library.iron_call(self._handle, encoded)))

    def call(self, operation: str, **arguments: Any) -> dict[str, Any]:
        """Run one operation.

        Returns the successful result. A refusal raises :class:`Refused`, a
        failure raises :class:`EngineFailure` — the distinction the engine
        itself draws, preserved so a caller can tell "fix the arguments" from
        "stop".
        """
        response = self.request({"name": operation, "arguments": arguments})

        if "error" in response:
            raise EngineFailure(response["error"].get("message", "unknown error"))

        result = response.get("result", {})
        status = result.get("status")
        if status == "refused":
            raise Refused(_text_of(result))
        if status == "failed":
            raise EngineFailure(_text_of(result))
        return result

    def __getattr__(self, name: str):
        """Expose every operation as a method.

        ``world.add_primitive(shape="box")`` rather than
        ``world.call("add_primitive", shape="box")``. Resolved against the live
        ontology, so an operation added to the engine is callable here with no
        change to this file — and a typo raises ``AttributeError`` naming the
        operations that do exist, rather than failing later inside the engine.
        """
        if name.startswith("_"):
            raise AttributeError(name)

        available = self.operations()
        if name not in available:
            raise AttributeError(
                f"the engine has no operation {name!r}; it offers: "
                + ", ".join(sorted(available))
            )

        def invoke(**arguments: Any) -> dict[str, Any]:
            return self.call(name, **arguments)

        invoke.__name__ = name
        invoke.__doc__ = available[name]
        return invoke

    # -- discovery --------------------------------------------------------

    def describe(self) -> dict[str, Any]:
        """The engine's ontology: what it holds and everything it can do."""
        if not self._handle:
            raise EngineFailure("this world has been closed")
        return json.loads(self._take_string(self._library.iron_describe(self._handle)))

    def operations(self) -> dict[str, str]:
        """Operation name to description, from the live ontology."""
        return {t["name"]: t.get("description", "") for t in self.describe().get("tools", [])}

    def tools(self) -> list[dict[str, Any]]:
        """Tool definitions, ready to hand to an agent runtime.

        Each is a JSON Schema for one operation. Pass this straight to an
        Anthropic or OpenAI tool-use loop, or serve it as an MCP tool list.
        """
        return self.describe().get("tools", [])

    def observe(self) -> dict[str, Any]:
        """Everything currently in the document."""
        return self.request({"method": "observe"})["result"]

    def meshes(self) -> list[dict[str, Any]]:
        """The meshes, with their measured properties."""
        return self.observe().get("instances", {}).get("mesh", [])

    def mesh_ids(self) -> list[int]:
        return [m["id"] for m in self.meshes()]

    def invariants(self) -> list[dict[str, str]]:
        """Any broken invariants. Empty when the document is sound."""
        return self.request({"method": "invariants"})["result"]["violations"]

    # -- history ----------------------------------------------------------

    def undo(self) -> bool:
        return bool(self.request({"method": "undo"})["result"]["undone"])

    def redo(self) -> bool:
        return bool(self.request({"method": "redo"})["result"]["redone"])

    # -- conveniences the hosts all need ----------------------------------

    def load(self, path: str, assume_frame: str | None = None) -> dict[str, Any]:
        """Read a file, letting it declare its own units where it can."""
        arguments: dict[str, Any] = {"path": str(path)}
        if assume_frame:
            arguments["assume_frame"] = assume_frame
        return self.call("import", **arguments)

    def save(self, path: str) -> dict[str, Any]:
        return self.call("export", path=str(path))

    def to_host(self, frame: str) -> dict[str, Any]:
        """Re-express the document in a host's convention.

        ``frame`` is one of ``blender``, ``unreal``, ``unity``, ``isaac_sim``,
        ``cad_mm``, ``gltf``. Units and handedness are converted together, and
        triangle winding is reversed when handedness changes — which is the
        step whose omission produces mirrored, inside-out imports.
        """
        return self.call("convert_frame", frame=frame)

    def prepare(self, target: str) -> dict[str, Any]:
        """Adapt the geometry for ``rendering``, ``printing`` or ``simulation``."""
        return self.call("prepare_for", target=target)

    def to_host_mesh(self) -> tuple[list[tuple[float, float, float]], list[list[int]]]:
        """The document as one vertex list and one face list.

        The shape every host mesh builder wants: ``from_pydata(vertices, [],
        faces)`` in Blender, ``Mesh.Mesh(...)`` in FreeCAD, a ``UDynamicMesh``
        in Unreal.

        Goes through a temporary OBJ rather than the observation, because the
        observation reports *properties* and a host needs *buffers*. OBJ is used
        because it keeps n-gons, which a host's own mesh type usually prefers to
        receive un-triangulated.
        """
        import tempfile

        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "exchange.obj")
            self.save(path)
            return read_obj_flat(path)


def message_of(result: dict[str, Any]) -> str:
    """The human-readable message out of an MCP-shaped result.

    Every plugin needs this — it is what goes in the host's status bar — and the
    obvious spelling, ``result["content"][0]["text"]``, raises on a result whose
    content is empty or whose first block is not text. Both are legal. So the
    lookup lives here once, tolerates either, and falls back to the raw result
    rather than throwing inside a host's UI callback, where an exception is a
    traceback in someone's console instead of a message.
    """
    content = result.get("content") or []
    for item in content:
        if item.get("type") == "text":
            return item.get("text", "")
    return json.dumps(result)


# The old private name, kept so nothing that imported it breaks.
_text_of = message_of


def read_obj_flat(path: str) -> tuple[list[tuple[float, float, float]], list[list[int]]]:
    """Read an OBJ as one vertex list and one face list.

    The shape a host mesh builder wants: ``from_pydata(vertices, [], faces)``
    in Blender, ``Mesh.Mesh(...)`` in FreeCAD.
    """
    vertices: list[tuple[float, float, float]] = []
    faces: list[list[int]] = []

    with open(path, "r", encoding="utf-8") as handle:
        for line in handle:
            parts = line.split("#")[0].split()
            if not parts:
                continue
            if parts[0] == "v":
                vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
            elif parts[0] == "f":
                faces.append([int(c.split("/")[0]) - 1 for c in parts[1:]])

    return vertices, faces


def version() -> str:
    """The engine's version."""
    return load_library().iron_version().decode()

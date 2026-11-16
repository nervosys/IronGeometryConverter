"""Compile the .NET binding and run its smoke test against the real engine.

Why a script rather than a project file
---------------------------------------
Building this normally needs a .NET SDK, which is a larger dependency than the
rest of the repository assumes — the engine itself needs only a Rust toolchain.
But the interop layer is the one part of the codebase that cannot be checked by
reading it: a ``DllImport`` whose signature has drifted still compiles, and a
string marshalled as ANSI still works until the first part name outside the
current code page.

So this finds whichever C# compiler is already present — the standalone SDK, or
Roslyn shipped with Visual Studio — and builds against the installed .NET
runtime's own assemblies. If neither is available it says so and exits without
failing, because an absent optional toolchain is not a broken repository.

Usage:

    cargo build --release -p iron-ffi
    python plugins/dotnet/build_and_test.py
"""

from __future__ import annotations

import glob
import json
import os
import platform
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
SOURCES = os.path.join(HERE, "IronGeometryConverter.Net")

# The runtime assemblies to compile against. These are implementation
# assemblies rather than reference assemblies, which is not how a real project
# should be built — but it needs no SDK, and for a smoke test that calls a
# handful of framework types it is exactly equivalent.
REFERENCES = [
    "System.Runtime",
    "System.Private.CoreLib",
    "System.Text.Json",
    "System.Console",
    "System.Runtime.InteropServices",
    "System.Collections",
    "System.Linq",
    "System.Memory",
    "netstandard",
]


def find_compiler() -> str | None:
    """A C# compiler, from the SDK or from Visual Studio."""
    on_path = shutil.which("csc")
    if on_path:
        return on_path

    if platform.system() != "Windows":
        return None

    patterns = [
        r"C:\Program Files\Microsoft Visual Studio\*\*\MSBuild\Current\Bin\Roslyn\csc.exe",
        r"C:\Program Files (x86)\Microsoft Visual Studio\*\*\MSBuild\Current\Bin\Roslyn\csc.exe",
    ]
    for pattern in patterns:
        found = sorted(glob.glob(pattern))
        if found:
            return found[-1]
    return None


def find_runtime() -> tuple[str, str] | None:
    """The newest installed .NET runtime directory, and its version."""
    roots = [
        r"C:\Program Files\dotnet\shared\Microsoft.NETCore.App",
        "/usr/share/dotnet/shared/Microsoft.NETCore.App",
        "/usr/lib/dotnet/shared/Microsoft.NETCore.App",
        os.path.expanduser("~/.dotnet/shared/Microsoft.NETCore.App"),
    ]
    for root in roots:
        if not os.path.isdir(root):
            continue
        versions = sorted(
            (v for v in os.listdir(root) if v[0].isdigit()),
            key=lambda v: [int(part) for part in v.split(".") if part.isdigit()],
        )
        if versions:
            return os.path.join(root, versions[-1]), versions[-1]
    return None


def engine_library() -> str | None:
    """The built shared library, wherever cargo put it."""
    explicit = os.environ.get("IRONGEOMETRYCONVERTER_LIB")
    if explicit and os.path.isfile(explicit):
        return explicit

    name = {
        "Windows": "irongeometryconverter.dll",
        "Darwin": "libirongeometryconverter.dylib",
    }.get(platform.system(), "libirongeometryconverter.so")

    candidates = [os.path.join(ROOT, "target", "release", name)]
    # `CARGO_TARGET_DIR` moves the build output, which this machine does.
    target_dir = os.environ.get("CARGO_TARGET_DIR")
    if target_dir:
        candidates.insert(0, os.path.join(target_dir, "release", name))

    for candidate in candidates:
        if os.path.isfile(candidate):
            return candidate
    return None


def skip(reason: str) -> int:
    print(f"skipped: {reason}")
    return 0


def main() -> int:
    compiler = find_compiler()
    if compiler is None:
        return skip(
            "no C# compiler found. Install a .NET SDK, or Visual Studio with "
            "the .NET workload, to build the SolidWorks and AutoCAD bindings."
        )

    runtime = find_runtime()
    if runtime is None:
        return skip("no .NET runtime found to compile against")
    runtime_dir, runtime_version = runtime

    library = engine_library()
    if library is None:
        return skip(
            "the engine library is not built. Run "
            "`cargo build --release -p iron-ffi` first."
        )

    print(f"compiler {compiler}")
    print(f"runtime  {runtime_version}")
    print(f"engine   {library}\n")

    with tempfile.TemporaryDirectory() as out:
        options = [
            "-nologo",
            "-nostdlib+",
            "-langversion:latest",
            "-nullable:enable",
            "-target:exe",
        ]
        for name in REFERENCES:
            path = os.path.join(runtime_dir, f"{name}.dll").replace("\\", "/")
            if os.path.isfile(path):
                options.append(f'-r:"{path}"')

        assembly = os.path.join(out, "SmokeTest.dll").replace("\\", "/")
        options.append(f'-out:"{assembly}"')
        for source in ("IronGeometryConverter.cs", "SmokeTest.cs"):
            options.append(f'"{os.path.join(SOURCES, source).replace(chr(92), "/")}"')

        response = os.path.join(out, "csc.rsp")
        with open(response, "w", encoding="utf-8") as handle:
            handle.write("\n".join(options))

        built = subprocess.run(
            [compiler, "-noconfig", f"@{response}"],
            capture_output=True,
            text=True,
        )
        if built.returncode != 0:
            print(built.stdout or built.stderr)
            return 1

        # A runtimeconfig is what lets `dotnet` run a bare assembly.
        with open(
            os.path.join(out, "SmokeTest.runtimeconfig.json"), "w", encoding="utf-8"
        ) as handle:
            json.dump(
                {
                    "runtimeOptions": {
                        "tfm": "net8.0",
                        "framework": {
                            "name": "Microsoft.NETCore.App",
                            "version": runtime_version,
                        },
                    }
                },
                handle,
            )

        # The loader looks beside the assembly, so the engine goes there.
        shutil.copy(library, os.path.join(out, os.path.basename(library)))

        run = subprocess.run(
            ["dotnet", assembly], capture_output=True, text=True, cwd=out
        )
        print(run.stdout, end="")
        if run.stderr:
            print(run.stderr, file=sys.stderr, end="")
        return run.returncode


if __name__ == "__main__":
    raise SystemExit(main())

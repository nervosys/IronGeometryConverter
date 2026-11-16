"""Run the plugins inside the real applications they are written for.

Why this is separate from `test_plugins.py`
-------------------------------------------
`test_plugins.py` runs every plugin against stub hosts. That is the harness you
run constantly: it needs nothing installed, it finishes in under a second, and
it catches most mistakes. What it cannot catch is anything about the *real*
host — an API that has changed shape between versions, a tessellation the engine
rejects, a unit convention the plugin assumed wrongly, or a binding that will not
load in the host's own interpreter, which is usually a different Python from the
one the stubs run on.

This script closes that gap for whichever hosts are actually installed. Each one
it cannot find is reported as not run — never as passed, because "we did not
check" and "we checked and it was fine" are different facts and collapsing them
is how a harness starts lying.

Usage:

    cargo build --release -p iron-ffi
    python plugins/tests/run_in_hosts.py

Exit status is non-zero only if a host was found *and* its checks failed.
"""

from __future__ import annotations

import argparse
import glob
import os
import platform
import shutil
import string
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def engine_library() -> str | None:
    """The built shared library, wherever cargo put it."""
    explicit = os.environ.get("IRONGEOMETRYCONVERTER_LIB")
    if explicit and os.path.isfile(explicit):
        return explicit

    name = {
        "Windows": "irongeometryconverter.dll",
        "Darwin": "libirongeometryconverter.dylib",
    }.get(platform.system(), "libirongeometryconverter.so")

    roots = []
    target_dir = os.environ.get("CARGO_TARGET_DIR")
    if target_dir:
        roots.append(target_dir)
    roots.append(os.path.join(REPO, "target"))

    for root in roots:
        for profile in ("release", "debug"):
            candidate = os.path.join(root, profile, name)
            if os.path.isfile(candidate):
                return candidate
    return None


def find_freecad() -> str | None:
    """A FreeCAD console executable, if one is installed."""
    for name in ("freecadcmd", "FreeCADCmd"):
        from shutil import which

        found = which(name)
        if found:
            return found

    patterns = {
        "Windows": [
            r"C:\Program Files\FreeCAD*\bin\freecadcmd.exe",
            os.path.expandvars(r"%LOCALAPPDATA%\Programs\FreeCAD*\bin\freecadcmd.exe"),
        ],
        "Darwin": ["/Applications/FreeCAD.app/Contents/Resources/bin/FreeCADCmd"],
    }.get(platform.system(), ["/usr/bin/freecadcmd", "/usr/local/bin/freecadcmd"])

    for pattern in patterns:
        found = sorted(glob.glob(pattern))
        if found:
            return found[-1]
    return None


def run_freecad(executable: str, library: str, out_dir: str) -> bool:
    """Drive `hosts/freecad_in_host.py` through FreeCAD's own interpreter."""
    # freecadcmd takes a script path, not a module, and runs it with no
    # arguments — so the parameters are baked into a small generated launcher
    # rather than passed on a command line that does not exist.
    launcher = os.path.join(out_dir, "_launch_freecad.py")
    with open(launcher, "w", encoding="utf-8") as handle:
        handle.write(
            "import sys\n"
            f"sys.path.insert(0, {os.path.join(HERE, 'hosts')!r})\n"
            "import freecad_in_host\n"
            f"raise SystemExit(freecad_in_host.main({REPO!r}, {library!r}, {out_dir!r}))\n"
        )

    # Results come back in a file, not on stdout: inside FreeCAD, `print`
    # reaches FreeCAD's console, which writes to the terminal handle directly
    # and never passes through this pipe.
    results_file = os.path.join(out_dir, "freecad_results.txt")
    if os.path.exists(results_file):
        os.remove(results_file)

    finished = subprocess.run(
        [executable, launcher], capture_output=True, text=True, cwd=out_dir
    )

    if not os.path.exists(results_file):
        print("   FreeCAD produced no results file — the script did not finish")
        tail = (finished.stdout + finished.stderr).strip()
        if tail:
            print("   last output: " + tail[-1500:].replace("\n", "\n   "))
        return False

    with open(results_file, "r", encoding="utf-8") as handle:
        lines = [line.rstrip("\n") for line in handle if line.strip()]

    for line in lines:
        print("   " + line)

    failures = [line for line in lines if line.startswith("FAIL")]
    print(f"   {len(lines)} checks, {len(failures)} failed")
    return not failures



# ---------------------------------------------------------------- Unreal
#
# Unreal is the only host that has to *build* before it can run, because its
# plugin is C++. That makes this the slowest check here by a wide margin — a
# cold build is a couple of minutes — and also the only one that can fail before
# a single assertion executes. Both of the defects it found on its first run
# were of that kind: a missing module dependency that failed at link, and a
# missing IMPLEMENT_MODULE that failed at load.

UNREAL_PROJECT_FILES = {
    "IronProbe.uproject": """{
  "FileVersion": 3,
  "EngineAssociation": "",
  "Description": "Harness project: builds and exercises the IronGeometryConverter plugin in a real editor.",
  "Modules": [ { "Name": "IronProbe", "Type": "Runtime", "LoadingPhase": "Default" } ],
  "Plugins": [
    { "Name": "PythonScriptPlugin", "Enabled": true },
    { "Name": "IronGeometryConverter", "Enabled": true }
  ]
}
""",
    "Source/IronProbe.Target.cs": """using UnrealBuildTool;

public class IronProbeTarget : TargetRules
{
    public IronProbeTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("IronProbe");
    }
}
""",
    "Source/IronProbeEditor.Target.cs": """using UnrealBuildTool;

public class IronProbeEditorTarget : TargetRules
{
    public IronProbeEditorTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("IronProbe");
    }
}
""",
    "Source/IronProbe/IronProbe.Build.cs": """using UnrealBuildTool;

public class IronProbe : ModuleRules
{
    public IronProbe(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;
        PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine" });
    }
}
""",
    "Source/IronProbe/IronProbe.h": "#pragma once\n\n#include \"CoreMinimal.h\"\n",
    "Source/IronProbe/IronProbe.cpp": """#include "IronProbe.h"
#include "Modules/ModuleManager.h"

IMPLEMENT_PRIMARY_GAME_MODULE(FDefaultGameModuleImpl, IronProbe, "IronProbe");
""",
}


def find_unreal() -> str | None:
    """The editor's commandlet binary, which is what runs Python headlessly."""
    explicit = os.environ.get("UNREAL_ENGINE_DIR")
    candidates = []
    if explicit:
        candidates.append(os.path.join(explicit, "Engine", "Binaries", "Win64", "UnrealEditor-Cmd.exe"))

    patterns = {
        "Windows": [
            r"C:\Program Files\Epic Games\UE_*\Engine\Binaries\Win64\UnrealEditor-Cmd.exe",
            r"D:\Program Files\Epic Games\UE_*\Engine\Binaries\Win64\UnrealEditor-Cmd.exe",
        ],
        "Linux": ["/opt/UnrealEngine*/Engine/Binaries/Linux/UnrealEditor-Cmd"],
    }.get(platform.system(), [])

    for pattern in patterns:
        candidates.extend(sorted(glob.glob(pattern), reverse=True))

    for candidate in candidates:
        if os.path.isfile(candidate) and _unreal_build_tool(candidate):
            return candidate
    return None


def _unreal_build_tool(executable: str) -> str | None:
    """The UnrealBuildTool wrapper that goes with an editor binary.

    Checked by `find_unreal` rather than later, so that an engine without build
    tools is reported as "not run" rather than counted as a host that passed.
    Unreal is the only plugin that must be compiled before it can be exercised,
    so an engine that cannot compile cannot check anything at all.
    """
    engine = os.path.abspath(os.path.join(os.path.dirname(executable), "..", ".."))
    name = "Build.bat" if platform.system() == "Windows" else "Build.sh"
    build = os.path.join(engine, "Build", "BatchFiles", name)
    return build if os.path.isfile(build) else None


def _unreal_workspace() -> str:
    """A build directory that is short enough for Unreal and has room for it.

    Two constraints, and they pull in different directions.

    **Short.** Unreal refuses to build when an intermediate path passes 260
    characters, and its own intermediates add about 150 to whatever it is given.
    A conventional temp directory is already too deep on Windows once a session
    id is in the path, so this uses a short directory at a drive root rather
    than `mkdtemp`. The failure it avoids reads
    `Result: Failed (OtherCompilationError)` under a wall of listed paths, which
    does not obviously mean "your directory is too deep".

    **Roomy.** A cold build is about 2.6 GB of intermediates, which is a poor
    thing to drop on a system drive that may be nearly full. So the default is
    the fixed drive with the most free space rather than wherever Windows
    happens to live. `IRONGEOMETRYCONVERTER_BUILD_DIR` overrides it.
    """
    explicit = os.environ.get("IRONGEOMETRYCONVERTER_BUILD_DIR")
    if explicit:
        os.makedirs(explicit, exist_ok=True)
        return explicit

    root = os.path.join(_roomiest_drive(), "ig-ue")
    os.makedirs(root, exist_ok=True)
    return root


def _roomiest_drive() -> str:
    """The drive root with the most free space, falling back to the system one.

    Only drives that already exist are considered, and a drive that cannot be
    queried is skipped rather than guessed at — a removable or disconnected one
    should not win by reporting nothing.
    """
    if platform.system() != "Windows":
        return os.sep

    best, best_free = None, -1
    for letter in string.ascii_uppercase:
        root = f"{letter}:" + os.sep
        if not os.path.isdir(root):
            continue
        try:
            free = shutil.disk_usage(root).free
        except OSError:
            continue
        if free > best_free:
            best, best_free = root, free

    return best or (os.environ.get("SystemDrive", "C:") + os.sep)


def run_unreal(executable: str, library: str, out_dir: str) -> bool:
    """Build the plugin into a throwaway project, then drive it from Python."""
    build = _unreal_build_tool(executable)
    if build is None:
        # Unreachable through `main`, which only calls this for an executable
        # `find_unreal` already vetted. Kept so a direct caller cannot skip the
        # check and read the silence as success.
        raise RuntimeError(f"no Unreal build tool beside {executable}")

    workspace = _unreal_workspace()
    project_dir = os.path.join(workspace, "IronProbe")
    shutil.rmtree(project_dir, ignore_errors=True)

    for relative, content in UNREAL_PROJECT_FILES.items():
        path = os.path.join(project_dir, relative)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(content)

    plugin = os.path.join(project_dir, "Plugins", "IronGeometryConverter")
    shutil.copytree(os.path.join(REPO, "plugins", "unreal", "IronGeometryConverter"), plugin)

    third_party = os.path.join(plugin, "ThirdParty", "IronGeometryConverter")
    include_dir = os.path.join(third_party, "include")
    lib_dir = os.path.join(third_party, "lib", "Win64")
    os.makedirs(include_dir, exist_ok=True)
    os.makedirs(lib_dir, exist_ok=True)
    shutil.copy2(os.path.join(REPO, "crates", "iron-ffi", "include", "irongeometryconverter.h"), include_dir)
    shutil.copy2(library, lib_dir)
    import_library = library + ".lib"
    if os.path.isfile(import_library):
        shutil.copy2(import_library, lib_dir)

    project = os.path.join(project_dir, "IronProbe.uproject")
    print("   building the plugin (a cold build takes a couple of minutes)")
    built = subprocess.run(
        [build, "IronProbeEditor", "Win64", "Development", f"-Project={project}",
         "-WaitMutex", "-NoHotReload"],
        capture_output=True, text=True, cwd=project_dir,
    )
    if built.returncode != 0:
        print("   the plugin did not build")
        for line in (built.stdout + built.stderr).splitlines():
            if "error" in line.lower() and "0 error" not in line.lower():
                print("   " + line.strip()[:220])
        return False
    print("   built")

    # The probe runs as a module so its own file stays importable and testable.
    launcher = os.path.join(project_dir, "_launch_unreal.py")
    with open(launcher, "w", encoding="utf-8") as handle:
        handle.write(
            "import os, sys, traceback\n"
            f"sys.path.insert(0, {os.path.join(HERE, 'hosts')!r})\n"
            f"out = {out_dir!r}\n"
            "try:\n"
            "    import unreal_in_host\n"
            "    unreal_in_host.main(out)\n"
            "except Exception:\n"
            "    traceback.print_exc()\n"
            "    with open(os.path.join(out, 'unreal_results.txt'), 'w', encoding='utf-8') as h:\n"
            "        h.write('FAIL  the probe raised:\\n' + traceback.format_exc())\n"
        )

    results_file = os.path.join(out_dir, "unreal_results.txt")
    if os.path.exists(results_file):
        os.remove(results_file)

    finished = subprocess.run(
        [executable, project, "-run=pythonscript", f"-script={launcher}",
         "-unattended", "-nop4", "-nosplash", "-NullRHI"],
        capture_output=True, text=True, cwd=project_dir,
    )

    if not os.path.exists(results_file):
        print("   Unreal produced no results file — the editor did not reach the probe")
        tail = (finished.stdout + finished.stderr).strip()
        if tail:
            print("   last output: " + tail[-1500:].replace("\n", "\n   "))
        return False

    with open(results_file, "r", encoding="utf-8") as handle:
        lines = [line.rstrip("\n") for line in handle if line.strip()]
    for line in lines:
        print("   " + line)

    failures = [line for line in lines if line.startswith("FAIL")]
    print(f"   {len(lines)} checks, {len(failures)} failed")
    return not failures


HOSTS = {
    "freecad": (find_freecad, run_freecad),
    "unreal": (find_unreal, run_unreal),
}

NOT_YET_AUTOMATED = {
    "blender": "has `--background --python`, but the add-on needs a `bpy` session; not yet written",
    "isaacsim": "needs an Omniverse Kit runtime",
    "solidworks": "COM automation, Windows and a licence",
    "autocad": "COM automation, Windows and a licence",
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", choices=sorted(HOSTS), help="run only this host")
    arguments = parser.parse_args()

    library = engine_library()
    if library is None:
        print("skipped: the engine library is not built. Run "
              "`cargo build --release -p iron-ffi` first.")
        return 0
    print(f"engine {library}\n")

    wanted = [arguments.host] if arguments.host else sorted(HOSTS)
    ran, failed, missing = 0, 0, []

    with tempfile.TemporaryDirectory() as out_dir:
        for name in wanted:
            find, run = HOSTS[name]
            executable = find()
            if executable is None:
                missing.append(name)
                print(f"{name}: not installed — not run")
                continue

            print(f"{name}: {executable}")
            ran += 1
            if not run(executable, library, out_dir):
                failed += 1
            print()

    for name, why in sorted(NOT_YET_AUTOMATED.items()):
        print(f"{name}: no in-host harness yet ({why})")

    print()
    if ran == 0:
        print("no hosts were available, so nothing was verified in a real host")
        return 0
    print(f"{ran} host(s) run, {failed} failed"
          + (f"; not installed: {', '.join(missing)}" if missing else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())

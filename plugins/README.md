# Plugins

Six host integrations, all driving the engine through one C function.

| Host | Directory | Language |
|---|---|---|
| Blender | `blender/` | Python add-on |
| FreeCAD | `freecad/` | Python workbench |
| Isaac Sim / Omniverse | `isaacsim/` | Kit extension |
| Unreal Engine | `unreal/` | C++ editor subsystem |
| SolidWorks | `solidworks/` | C# COM add-in |
| AutoCAD | `autocad/` | C# command class |

Shared code:

- `python/` — the ctypes binding used by Blender, FreeCAD and Isaac Sim.
- `dotnet/` — the interop wrapper used by SolidWorks and AutoCAD.

Two shared bindings rather than six, for the same reason the C ABI is five
functions rather than forty: a binding per host is a binding per host to keep in
step, and in practice they do not.

See [../docs/PLUGINS.md](../docs/PLUGINS.md) for building and installing each.

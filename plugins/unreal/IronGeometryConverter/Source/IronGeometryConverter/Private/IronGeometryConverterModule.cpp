// Copyright Nervosys. Licensed under MIT OR Apache-2.0.

#include "Modules/ModuleManager.h"

/**
 * The module's entry point.
 *
 * Every Unreal module needs one of these: it is the exported symbol the module
 * manager calls after loading the DLL. Without it the library loads perfectly
 * well and then has nothing to initialise, which the editor reports as
 *
 *     Plugin 'IronGeometryConverter' failed to load because module 'IronGeometryConverter'
 *     could not be initialized successfully after it was loaded.
 *
 * followed by an access violation as the engine unwinds. Nothing in the plugin
 * is wrong at that point — the subsystem, the C ABI and the geometry are all
 * fine — but none of it is reachable, because the module never starts.
 *
 * `FDefaultModuleImpl` is the right base here rather than a custom
 * `IModuleInterface`: the engine library is loaded by
 * `UIronGeometryConverterSubsystem::Initialize` and released by its `Deinitialize`, so
 * the module itself has no startup or shutdown work of its own to do. Putting
 * the library handling here instead would tie it to module lifetime rather than
 * subsystem lifetime, which is the wrong scope — a subsystem can be torn down
 * and rebuilt while the module stays loaded.
 */
IMPLEMENT_MODULE(FDefaultModuleImpl, IronGeometryConverter);

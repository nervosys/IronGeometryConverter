// Copyright Nervosys. Licensed under MIT OR Apache-2.0.

using System.IO;
using UnrealBuildTool;

public class IronGeometry : ModuleRules
{
    public IronGeometry(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new string[]
        {
            "Core", "CoreUObject", "Engine", "Json", "JsonUtilities",
        });

        PrivateDependencyModuleNames.AddRange(new string[]
        {
            "Slate", "SlateCore", "UnrealEd", "StaticMeshDescription", "MeshDescription",
            // Supplies IPluginManager, which LibraryPath() uses to find the
            // engine library beside the plugin. Its header is reachable through
            // Core's include paths, so omitting this module still *compiles* —
            // it fails at link, which is why a build was the only thing that
            // could catch it.
            "Projects",
        });

        // The engine is a C library. Its header is checked in; the built
        // library is expected beside it, which is what `cargo build --release
        // -p iron-ffi` followed by a copy produces.
        string ThirdParty = Path.Combine(ModuleDirectory, "..", "..", "ThirdParty", "IronGeometry");
        PublicIncludePaths.Add(Path.Combine(ThirdParty, "include"));

        string LibraryDir = Path.Combine(ThirdParty, "lib", Target.Platform.ToString());
        if (Target.Platform == UnrealTargetPlatform.Win64)
        {
            PublicAdditionalLibraries.Add(Path.Combine(LibraryDir, "irongeometry.dll.lib"));
            // Staged so a packaged build carries it; without this the editor
            // works and the cooked game fails to start.
            RuntimeDependencies.Add("$(BinaryOutputDir)/irongeometry.dll",
                Path.Combine(LibraryDir, "irongeometry.dll"));
            PublicDelayLoadDLLs.Add("irongeometry.dll");
        }
        else if (Target.Platform == UnrealTargetPlatform.Mac)
        {
            PublicAdditionalLibraries.Add(Path.Combine(LibraryDir, "libirongeometry.dylib"));
            RuntimeDependencies.Add("$(BinaryOutputDir)/libirongeometry.dylib",
                Path.Combine(LibraryDir, "libirongeometry.dylib"));
        }
        else
        {
            PublicAdditionalLibraries.Add(Path.Combine(LibraryDir, "libirongeometry.so"));
            RuntimeDependencies.Add("$(BinaryOutputDir)/libirongeometry.so",
                Path.Combine(LibraryDir, "libirongeometry.so"));
        }
    }
}

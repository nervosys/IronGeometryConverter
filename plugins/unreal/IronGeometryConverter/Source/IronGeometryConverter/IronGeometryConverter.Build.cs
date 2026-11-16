// Copyright Nervosys. Licensed under MIT OR Apache-2.0.

using System.IO;
using UnrealBuildTool;

public class IronGeometryConverter : ModuleRules
{
    public IronGeometryConverter(ReadOnlyTargetRules Target) : base(Target)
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
        string ThirdParty = Path.Combine(ModuleDirectory, "..", "..", "ThirdParty", "IronGeometryConverter");
        PublicIncludePaths.Add(Path.Combine(ThirdParty, "include"));

        string LibraryDir = Path.Combine(ThirdParty, "lib", Target.Platform.ToString());
        if (Target.Platform == UnrealTargetPlatform.Win64)
        {
            PublicAdditionalLibraries.Add(Path.Combine(LibraryDir, "irongeometryconverter.dll.lib"));
            // Staged so a packaged build carries it; without this the editor
            // works and the cooked game fails to start.
            RuntimeDependencies.Add("$(BinaryOutputDir)/irongeometryconverter.dll",
                Path.Combine(LibraryDir, "irongeometryconverter.dll"));
            PublicDelayLoadDLLs.Add("irongeometryconverter.dll");
        }
        else if (Target.Platform == UnrealTargetPlatform.Mac)
        {
            PublicAdditionalLibraries.Add(Path.Combine(LibraryDir, "libirongeometryconverter.dylib"));
            RuntimeDependencies.Add("$(BinaryOutputDir)/libirongeometryconverter.dylib",
                Path.Combine(LibraryDir, "libirongeometryconverter.dylib"));
        }
        else
        {
            PublicAdditionalLibraries.Add(Path.Combine(LibraryDir, "libirongeometryconverter.so"));
            RuntimeDependencies.Add("$(BinaryOutputDir)/libirongeometryconverter.so",
                Path.Combine(LibraryDir, "libirongeometryconverter.so"));
        }
    }
}

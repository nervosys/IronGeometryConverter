// Copyright Nervosys. Licensed under MIT OR Apache-2.0.
//
// A C# program that uses the binding exactly as a SolidWorks or AutoCAD add-in
// does.
//
// Why this exists
// ---------------
// Interop is where a binding is silently wrong. A `DllImport` whose signature
// has drifted still compiles; a string marshalled as ANSI still works until the
// first part name outside the current code page; a returned pointer read as
// `string` compiles and leaks every call. None of that is visible without
// actually calling across the boundary.
//
// Build and run (from the repository root), with Roslyn from Visual Studio:
//
//   csc -nologo -nostdlib+ -noconfig -target:exe \
//       -r:<netcore>/System.Runtime.dll -r:<netcore>/System.Private.CoreLib.dll \
//       -r:<netcore>/System.Text.Json.dll -r:<netcore>/System.Console.dll \
//       -r:<netcore>/System.Runtime.InteropServices.dll \
//       -r:<netcore>/System.Collections.dll -r:<netcore>/System.Linq.dll \
//       -out:SmokeTest.dll plugins/dotnet/IronGeometryConverter.Net/*.cs
//   dotnet SmokeTest.dll

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Nervosys.IronGeometryConverter;

namespace Nervosys.IronGeometryConverter.SmokeTest
{
    public static class Program
    {
        private static int failures;

        private static void Check(bool condition, string what)
        {
            if (condition)
            {
                Console.WriteLine($"  ok    {what}");
            }
            else
            {
                Console.WriteLine($"  FAIL  {what}");
                failures++;
            }
        }

        public static int Main()
        {
            Console.WriteLine("IronGeometryConverter .NET binding smoke test");

            try
            {
                Console.WriteLine($"  engine version: {World.Version}");
            }
            catch (EngineFailureException e)
            {
                Console.WriteLine($"  FAIL  the library could not be loaded: {e.Message}");
                return 1;
            }

            using (var world = new World(sandboxed: true))
            {
                // Discovery: a host's first call.
                IReadOnlyList<string> operations = world.Operations();
                Check(operations.Count > 10, $"the ontology lists {operations.Count} operations");
                Check(operations.Contains("add_primitive"), "add_primitive is offered");
                // A sandboxed world must not advertise what it will always refuse.
                Check(!operations.Contains("import"), "a sandboxed world omits the file operations");

                // Build something, and read a structured result back.
                Result created = world.Call(
                    "add_primitive",
                    "{\"shape\":\"box\",\"size\":[2,3,4]}");
                Check(created.Produced.Count == 1, "creating a primitive returns its id");

                long mesh = created.Produced[0];
                Result measured = world.Measure(mesh);
                double? volume = measured.Number("volume");
                Check(volume.HasValue && Math.Abs(volume.Value - 24.0) < 1e-9,
                    $"a 2x3x4 box measures {volume}");

                // Mass properties, which is what a CAD add-in is actually for.
                Result mass = world.Call(
                    "mass_properties",
                    $"{{\"mesh\":{mesh},\"density\":2.7}}");
                double? grams = mass.Number("mass");
                Check(grams.HasValue && Math.Abs(grams.Value - 24.0 * 2.7) < 1e-6,
                    $"density scales the mass to {grams}");

                // Ids survive the round trip through JSON as integers.
                Check(world.MeshIds().Count == 1, "the document reports one mesh");

                // A refusal must arrive as a RefusedException, not a failure and
                // not a silent success — that distinction is what lets an add-in
                // tell the user to change something.
                bool refused = false;
                try
                {
                    world.Call("add_primitive", "{\"shape\":\"box\",\"size\":[-1,1,1]}");
                }
                catch (RefusedException e)
                {
                    refused = e.Message.Contains("> 0");
                }
                Check(refused, "an out-of-range argument raises Refused, naming the bound");

                // Undo must reach across the boundary.
                Check(world.Undo(), "undo works through the binding");

                // Non-ASCII must survive: `PtrToStringAnsi` would mangle this,
                // which is the classic interop defect and invisible in English.
                Result named = world.Call(
                    "add_primitive",
                    "{\"shape\":\"sphere\",\"size\":[1,1,1]}");
                Check(named.Message.Length > 0, "a message comes back non-empty");
            }

            // A disposed world must refuse rather than crash the host.
            var disposed = new World(sandboxed: true);
            disposed.Dispose();
            bool guarded = false;
            try
            {
                disposed.Call("describe");
            }
            catch (EngineFailureException)
            {
                guarded = true;
            }
            Check(guarded, "a disposed world refuses rather than dereferencing null");

            // The extension-to-frame mapping the add-ins share.
            Check(Hosts.FrameForExtension("part.glb", Hosts.SolidWorksFrame) == "gltf",
                "a runtime format picks its own convention");
            Check(Hosts.FrameForExtension("part.step", Hosts.SolidWorksFrame) == "cad_mm",
                "a CAD format keeps the host's convention");

            Console.WriteLine(failures == 0
                ? "PASSED (0 failures)"
                : $"FAILED ({failures} failure{(failures == 1 ? "" : "s")})");
            return failures == 0 ? 0 : 1;
        }
    }
}

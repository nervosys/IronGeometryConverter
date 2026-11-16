// Copyright Nervosys. Licensed under MIT OR Apache-2.0.
//
// IronGeometryConverter for SolidWorks.
//
// What it adds
// ------------
// SolidWorks exports STEP and STL perfectly well. What it does not do is get a
// part into a runtime or a simulator with the units and handedness converted
// properly, nor tell you what an export discarded. Both are this add-in's job:
//
//   * "Export for runtime" writes glTF or USD with millimetres converted to
//     metres, Z-up preserved, and triangle winding reversed where the target is
//     left-handed. Skipping any one of those produces the mirrored, inside-out
//     part that every game pipeline has seen.
//   * "Check for printing" reports whether the tessellated body is actually
//     watertight, which a slicer needs and which SolidWorks does not ask.
//
// Registration
// ------------
// Build as a class library targeting the SolidWorks interop assemblies, then
// register for COM:
//
//     regasm /codebase IronGeometryConverterAddIn.dll
//
// `irongeometryconverter.dll` must sit beside it or on the PATH.

using System;
using System.IO;
using System.Runtime.InteropServices;
using Microsoft.Win32;
using Nervosys.IronGeometryConverter;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;
using SolidWorks.Interop.swpublished;

namespace Nervosys.IronGeometryConverter.SolidWorksAddIn
{
    [ComVisible(true)]
    [Guid("8B0A1C74-3E4F-4A2D-9B6E-1F7C2D5A9E30")]
    [ProgId("Nervosys.IronGeometryConverter.SolidWorksAddIn")]
    public class IronGeometryConverterAddIn : ISwAddin
    {
        private const string Title = "IronGeometryConverter";
        private const string Description =
            "Export with units and handedness converted, and check geometry for printing.";

        private ISldWorks application;
        private int cookie;

        // -- COM registration -------------------------------------------------

        [ComRegisterFunction]
        public static void RegisterFunction(Type type)
        {
            string key = $@"SOFTWARE\SolidWorks\Addins\{{{type.GUID}}}";
            using (RegistryKey addin = Registry.LocalMachine.CreateSubKey(key))
            {
                // 0 means "present but not loaded at startup", which is the
                // polite default: an add-in that loads itself into every session
                // is a good way to be uninstalled.
                addin.SetValue(null, 0);
                addin.SetValue("Title", Title);
                addin.SetValue("Description", Description);
            }

            using (RegistryKey startup = Registry.CurrentUser.CreateSubKey(
                $@"Software\SolidWorks\AddInsStartup\{{{type.GUID}}}"))
            {
                startup.SetValue(null, 0);
            }
        }

        [ComUnregisterFunction]
        public static void UnregisterFunction(Type type)
        {
            Registry.LocalMachine.DeleteSubKey($@"SOFTWARE\SolidWorks\Addins\{{{type.GUID}}}", false);
            Registry.CurrentUser.DeleteSubKey(
                $@"Software\SolidWorks\AddInsStartup\{{{type.GUID}}}", false);
        }

        // -- ISwAddin ---------------------------------------------------------

        public bool ConnectToSW(object thisSW, int addinCookie)
        {
            application = (ISldWorks)thisSW;
            cookie = addinCookie;
            application.SetAddinCallbackInfo2(0, this, cookie);

            try
            {
                application.SendMsgToUser2(
                    $"IronGeometryConverter {World.Version} loaded.",
                    (int)swMessageBoxIcon_e.swMbInformation,
                    (int)swMessageBoxBtn_e.swMbOk);
            }
            catch (EngineFailureException e)
            {
                // Reported rather than thrown: a missing library must not stop
                // SolidWorks starting, and the user needs to know why the menu
                // does nothing.
                application.SendMsgToUser2(
                    $"IronGeometryConverter could not load its engine: {e.Message}",
                    (int)swMessageBoxIcon_e.swMbWarning,
                    (int)swMessageBoxBtn_e.swMbOk);
            }

            AddMenu();
            return true;
        }

        public bool DisconnectFromSW()
        {
            application.RemoveMenu((int)swDocumentTypes_e.swDocPART, Title, "");
            application.RemoveMenu((int)swDocumentTypes_e.swDocASSEMBLY, Title, "");
            application = null;
            GC.Collect();
            return true;
        }

        private void AddMenu()
        {
            foreach (swDocumentTypes_e documentType in new[]
            {
                swDocumentTypes_e.swDocPART,
                swDocumentTypes_e.swDocASSEMBLY,
            })
            {
                application.AddMenu((int)documentType, Title, 0);
                application.AddMenuItem5((int)documentType, this, Title,
                    -1, "ExportForRuntime", "", "Export for a runtime (glTF, USD)", new[] { 0 }, "");
                application.AddMenuItem5((int)documentType, this, Title,
                    -1, "CheckForPrinting", "", "Check this body is watertight", new[] { 0 }, "");
                application.AddMenuItem5((int)documentType, this, Title,
                    -1, "WriteTiledArchive", "", "Write a streamable tiled archive", new[] { 0 }, "");
            }
        }

        // -- commands ---------------------------------------------------------

        /// <summary>Tessellate the active document to a temporary STL.</summary>
        /// <remarks>
        /// SolidWorks' own exporter is used for this leg: it already knows about
        /// configurations, suppressed features and the evaluated state of the
        /// model, and reimplementing that here would go wrong in exactly the
        /// cases that matter.
        /// </remarks>
        private string StageActiveDocument(string directory)
        {
            IModelDoc2 document = (IModelDoc2)application.ActiveDoc;
            if (document == null)
            {
                Report("Open a part or assembly first.", swMessageBoxIcon_e.swMbWarning);
                return null;
            }

            string staged = Path.Combine(directory, "staged.stl");
            int errors = 0, warnings = 0;
            if (!document.Extension.SaveAs(staged, (int)swSaveAsVersion_e.swSaveAsCurrentVersion,
                    (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings))
            {
                Report($"SolidWorks could not tessellate this document (error {errors}).",
                    swMessageBoxIcon_e.swMbWarning);
                return null;
            }
            return staged;
        }

        public void ExportForRuntime()
        {
            string destination = Ask("Export for a runtime",
                "glTF binary (*.glb)|*.glb|glTF (*.gltf)|*.gltf|USD ASCII (*.usda)|*.usda|" +
                "STEP (*.step)|*.step|IronGeometryConverter archive (*.igx)|*.igx");
            if (destination == null)
            {
                return;
            }

            RunWithStagedDocument(destination, (world, staged) =>
            {
                // SolidWorks STL declares no units, so the frame is stated
                // rather than guessed. This is the single most important line in
                // the add-in: without it the part is 1000x wrong.
                world.Load(staged, Hosts.SolidWorksFrame);
                world.PrepareFor("printing");
                world.ToFrame(Hosts.FrameForExtension(destination, Hosts.SolidWorksFrame));

                Result written = world.Save(destination);
                string message = written.Message;
                foreach (string warning in written.Warnings)
                {
                    message += "\n\nlost in conversion: " + warning;
                }
                Report(message, swMessageBoxIcon_e.swMbInformation);
            });
        }

        public void CheckForPrinting()
        {
            RunWithStagedDocument(null, (world, staged) =>
            {
                world.Load(staged, Hosts.SolidWorksFrame);
                world.PrepareFor("printing");

                var ids = world.MeshIds();
                if (ids.Count == 0)
                {
                    Report("This document produced no mesh geometry.", swMessageBoxIcon_e.swMbWarning);
                    return;
                }

                Result topology = world.Inspect(ids[0]);
                Result measured = world.Measure(ids[0]);
                Report($"{topology.Message}\n\n{measured.Message}", swMessageBoxIcon_e.swMbInformation);
            });
        }

        public void WriteTiledArchive()
        {
            string destination = Ask("Write a tiled archive",
                "IronGeometryConverter archive (*.igx)|*.igx");
            if (destination == null)
            {
                return;
            }

            RunWithStagedDocument(destination, (world, staged) =>
            {
                world.Load(staged, Hosts.SolidWorksFrame);
                Result written = world.Call("tile",
                    $"{{\"path\":{System.Text.Json.JsonSerializer.Serialize(destination)}," +
                    "\"faces_per_tile\":8192}");
                Report(written.Message, swMessageBoxIcon_e.swMbInformation);
            });
        }

        // -- plumbing ---------------------------------------------------------

        private void RunWithStagedDocument(string _, Action<World, string> body)
        {
            string directory = Path.Combine(Path.GetTempPath(), "irongeometryconverter-" + Guid.NewGuid());
            Directory.CreateDirectory(directory);
            try
            {
                string staged = StageActiveDocument(directory);
                if (staged == null)
                {
                    return;
                }

                using (var world = new World())
                {
                    body(world, staged);
                }
            }
            catch (RefusedException e)
            {
                // A refusal is the engine correctly declining something; the
                // user can act on it, so it is a warning rather than an error.
                Report(e.Message, swMessageBoxIcon_e.swMbWarning);
            }
            catch (EngineFailureException e)
            {
                Report("IronGeometryConverter failed: " + e.Message, swMessageBoxIcon_e.swMbStop);
            }
            finally
            {
                try { Directory.Delete(directory, true); } catch (IOException) { }
            }
        }

        private string Ask(string title, string filter)
        {
            var dialog = new System.Windows.Forms.SaveFileDialog
            {
                Title = title,
                Filter = filter,
            };
            return dialog.ShowDialog() == System.Windows.Forms.DialogResult.OK ? dialog.FileName : null;
        }

        private void Report(string message, swMessageBoxIcon_e icon)
        {
            application.SendMsgToUser2(message, (int)icon, (int)swMessageBoxBtn_e.swMbOk);
        }

        // Menu items are enabled whenever a document is open.
        public int EnableExportForRuntime() => application?.ActiveDoc != null ? 1 : 0;
        public int EnableCheckForPrinting() => EnableExportForRuntime();
        public int EnableWriteTiledArchive() => EnableExportForRuntime();
    }
}

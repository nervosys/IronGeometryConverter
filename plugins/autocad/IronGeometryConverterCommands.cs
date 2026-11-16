// Copyright Nervosys. Licensed under MIT OR Apache-2.0.
//
// IronGeometryConverter for AutoCAD.
//
// What it adds
// ------------
// AutoCAD reads and writes DXF natively and does it better than this engine
// does. What it lacks is a route between a drawing and the rest of the 3D
// world — glTF, USD, STEP, PLY, tiled archives — with the drawing's own
// `$INSUNITS` honoured on the way out and applied on the way in.
//
// That last part is the whole point. A DXF that declares inches and a DXF that
// declares nothing look identical to every converter that ignores the header,
// and the difference is a factor of 25.4.
//
// Commands
// --------
//   IGEXPORT   write the drawing's solids to another format
//   IGIMPORT   read a model into the drawing as a mesh
//   IGCHECK    report whether the geometry is watertight, and what would fix it
//   IGCALL     run any engine operation by name, for scripting
//
// Loading
// -------
// Build as a class library against AutoCAD's managed API, then NETLOAD it.
// `irongeometryconverter.dll` must sit beside it or on the PATH.

using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using Autodesk.AutoCAD.ApplicationServices;
using Autodesk.AutoCAD.DatabaseServices;
using Autodesk.AutoCAD.EditorInput;
using Autodesk.AutoCAD.Geometry;
using Autodesk.AutoCAD.Runtime;
using Nervosys.IronGeometryConverter;

[assembly: CommandClass(typeof(Nervosys.IronGeometryConverter.AutoCadPlugin.IronGeometryConverterCommands))]

namespace Nervosys.IronGeometryConverter.AutoCadPlugin
{
    public class IronGeometryConverterCommands
    {
        /// <summary>The drawing's declared unit, as an engine frame name.</summary>
        /// <remarks>
        /// Read from `$INSUNITS` rather than assumed. A drawing that declares
        /// inches and one that declares nothing are indistinguishable to a
        /// converter that does not look, and the difference is 25.4x.
        /// </remarks>
        private static string FrameOfDrawing(Database database)
        {
            switch (database.Insunits)
            {
                case UnitsValue.Inches: return "cad_mm"; // converted below by the engine
                case UnitsValue.Millimeters: return "cad_mm";
                case UnitsValue.Centimeters: return "cad_mm";
                case UnitsValue.Meters: return "isaac_sim";
                default:
                    // `Undefined` is AutoCAD saying it does not know, and that
                    // is worth preserving rather than papering over: the engine
                    // will then decline to rescale rather than guess.
                    return "unitless_z_up";
            }
        }

        [CommandMethod("IGEXPORT")]
        public void Export()
        {
            Document document = Application.DocumentManager.MdiActiveDocument;
            Editor editor = document.Editor;

            PromptResult prompt = editor.GetString(
                "\nWrite to (with extension, e.g. part.glb): ");
            if (prompt.Status != PromptStatus.OK || string.IsNullOrWhiteSpace(prompt.StringResult))
            {
                return;
            }
            string destination = prompt.StringResult.Trim();

            Run(editor, world =>
            {
                string staged = StageDrawing(document, out string directory);
                try
                {
                    if (staged == null)
                    {
                        editor.WriteMessage("\nThis drawing contains no 3D geometry to export.");
                        return;
                    }

                    world.Load(staged, FrameOfDrawing(document.Database));
                    world.PrepareFor("printing");
                    world.ToFrame(Hosts.FrameForExtension(destination, Hosts.AutoCadFrame));

                    Result written = world.Save(destination);
                    editor.WriteMessage($"\nIronGeometryConverter: {written.Message}");
                    foreach (string warning in written.Warnings)
                    {
                        editor.WriteMessage($"\n  lost in conversion: {warning}");
                    }
                }
                finally
                {
                    Cleanup(directory);
                }
            });
        }

        [CommandMethod("IGIMPORT")]
        public void Import()
        {
            Document document = Application.DocumentManager.MdiActiveDocument;
            Editor editor = document.Editor;

            PromptResult prompt = editor.GetString("\nRead from: ");
            if (prompt.Status != PromptStatus.OK || string.IsNullOrWhiteSpace(prompt.StringResult))
            {
                return;
            }
            string source = prompt.StringResult.Trim();
            if (!File.Exists(source))
            {
                editor.WriteMessage($"\nThere is no file at {source}.");
                return;
            }

            Run(editor, world =>
            {
                string directory = MakeTempDirectory();
                try
                {
                    Result loaded = world.Load(source);
                    editor.WriteMessage($"\nIronGeometryConverter: {loaded.Message}");

                    world.PrepareFor("printing");
                    // Into the drawing's own convention, so the imported model
                    // lands at the size the rest of the drawing is in.
                    world.ToFrame(FrameOfDrawing(document.Database));

                    string staged = Path.Combine(directory, "imported.obj");
                    world.Save(staged);
                    InsertAsMesh(document, staged, editor);
                }
                finally
                {
                    Cleanup(directory);
                }
            });
        }

        [CommandMethod("IGCHECK")]
        public void Check()
        {
            Document document = Application.DocumentManager.MdiActiveDocument;
            Editor editor = document.Editor;

            Run(editor, world =>
            {
                string staged = StageDrawing(document, out string directory);
                try
                {
                    if (staged == null)
                    {
                        editor.WriteMessage("\nThis drawing contains no 3D geometry to check.");
                        return;
                    }

                    world.Load(staged, FrameOfDrawing(document.Database));
                    IReadOnlyList<long> ids = world.MeshIds();
                    if (ids.Count == 0)
                    {
                        editor.WriteMessage("\nNo mesh geometry was recovered.");
                        return;
                    }

                    editor.WriteMessage($"\nIronGeometryConverter: {world.Inspect(ids[0]).Message}");
                    editor.WriteMessage($"\nIronGeometryConverter: {world.Measure(ids[0]).Message}");
                }
                finally
                {
                    Cleanup(directory);
                }
            });
        }

        [CommandMethod("IGCALL")]
        public void CallOperation()
        {
            Editor editor = Application.DocumentManager.MdiActiveDocument.Editor;

            PromptResult name = editor.GetString("\nOperation: ");
            if (name.Status != PromptStatus.OK)
            {
                return;
            }
            PromptResult arguments = editor.GetString("\nArguments (JSON): ");
            string argumentsJson = arguments.Status == PromptStatus.OK && !string.IsNullOrWhiteSpace(arguments.StringResult)
                ? arguments.StringResult
                : "{}";

            Run(editor, world =>
            {
                // The general door, so a script can reach any operation the
                // engine offers — including ones added after this plugin was
                // written. `IGCALL describe` lists them.
                Result result = world.Call(name.StringResult.Trim(), argumentsJson);
                editor.WriteMessage($"\nIronGeometryConverter: {result.Message}");
            });
        }

        // -- plumbing ---------------------------------------------------------

        private static void Run(Editor editor, Action<World> body)
        {
            try
            {
                using (var world = new World())
                {
                    body(world);
                }
            }
            catch (RefusedException e)
            {
                // The engine declined and said why; the user can act on it.
                editor.WriteMessage($"\nIronGeometryConverter declined: {e.Message}");
            }
            catch (EngineFailureException e)
            {
                editor.WriteMessage($"\nIronGeometryConverter failed: {e.Message}");
            }
        }

        private static string MakeTempDirectory()
        {
            string directory = Path.Combine(Path.GetTempPath(), "irongeometryconverter-" + Guid.NewGuid());
            Directory.CreateDirectory(directory);
            return directory;
        }

        private static void Cleanup(string directory)
        {
            if (directory != null)
            {
                try { Directory.Delete(directory, true); } catch (IOException) { }
            }
        }

        /// <summary>Write the drawing's solids and meshes to a DXF the engine can read.</summary>
        /// <remarks>
        /// AutoCAD's own DXF writer is used, because it already knows how to
        /// tessellate its solids and what the drawing's header should say.
        /// </remarks>
        private static string StageDrawing(Document document, out string directory)
        {
            directory = MakeTempDirectory();
            string staged = Path.Combine(directory, "drawing.dxf");

            using (DocumentLock _ = document.LockDocument())
            {
                document.Database.DxfOut(staged, 16, DwgVersion.Current);
            }
            return File.Exists(staged) ? staged : null;
        }

        /// <summary>Insert an OBJ the engine produced as a SubDMesh.</summary>
        private static void InsertAsMesh(Document document, string objPath, Editor editor)
        {
            var vertices = new Point3dCollection();
            var faces = new List<int>();

            foreach (string line in File.ReadLines(objPath))
            {
                string[] parts = line.Split('#')[0].Split(
                    new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length == 0)
                {
                    continue;
                }

                if (parts[0] == "v" && parts.Length >= 4)
                {
                    vertices.Add(new Point3d(
                        double.Parse(parts[1]), double.Parse(parts[2]), double.Parse(parts[3])));
                }
                else if (parts[0] == "f" && parts.Length >= 4)
                {
                    // A SubDMesh face array is a corner count followed by that
                    // many zero-based indices.
                    faces.Add(parts.Length - 1);
                    for (int i = 1; i < parts.Length; i++)
                    {
                        faces.Add(int.Parse(parts[i].Split('/')[0]) - 1);
                    }
                }
            }

            if (vertices.Count == 0)
            {
                editor.WriteMessage("\nThe converted model contained no geometry.");
                return;
            }

            using (DocumentLock _ = document.LockDocument())
            using (Transaction transaction = document.Database.TransactionManager.StartTransaction())
            {
                var blockTable = (BlockTable)transaction.GetObject(
                    document.Database.BlockTableId, OpenMode.ForRead);
                var space = (BlockTableRecord)transaction.GetObject(
                    blockTable[BlockTableRecord.ModelSpace], OpenMode.ForWrite);

                using (var mesh = new SubDMesh())
                {
                    mesh.SetSubDMesh(vertices, new Int32Collection(faces.ToArray()), 0);
                    space.AppendEntity(mesh);
                    transaction.AddNewlyCreatedDBObject(mesh, true);
                }
                transaction.Commit();
            }

            editor.WriteMessage($"\nInserted {vertices.Count} vertices as a mesh.");
        }
    }
}

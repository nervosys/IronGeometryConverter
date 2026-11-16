// Copyright Nervosys. Licensed under MIT OR Apache-2.0.
//
// IronGeometryConverter — .NET binding.
//
// One binding, two hosts: SolidWorks and AutoCAD are both .NET add-in
// environments, and both drive the engine through this file rather than
// through bindings of their own.
//
// Why it is this short
// --------------------
// The C ABI is five functions, and the interesting one takes a JSON request and
// returns a JSON response. So this file declares five imports, and every
// operation the engine offers — present and future — is reachable without
// touching it again. A conventional interop layer would declare one signature
// per operation and would fall behind the engine the first time someone added
// one.

using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.Json;

namespace Nervosys.IronGeometryConverter
{
    /// <summary>The engine declined the request and said why. Change the arguments and retry.</summary>
    public class RefusedException : Exception
    {
        public RefusedException(string message) : base(message) { }
    }

    /// <summary>The engine broke, or the request never reached it. Not recoverable by retrying.</summary>
    public class EngineFailureException : Exception
    {
        public EngineFailureException(string message) : base(message) { }
        public EngineFailureException(string message, Exception inner) : base(message, inner) { }
    }

    /// <summary>The native entry points.</summary>
    internal static class Native
    {
        // The library name without an extension, so the same declaration works
        // on Windows, Linux and macOS.
        private const string Library = "irongeometryconverter";

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr iron_version();

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr iron_world_new();

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr iron_world_new_sandboxed();

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void iron_world_free(IntPtr world);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern void iron_string_free(IntPtr text);

        // The request is marshalled by hand rather than declared as a string,
        // because .NET's default marshalling is ANSI and would mangle any
        // non-ASCII path.
        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr iron_call(IntPtr world, byte[] request);

        [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
        internal static extern IntPtr iron_describe(IntPtr world);
    }

    /// <summary>The result of one operation.</summary>
    public sealed class Result
    {
        /// <summary>What happened, in one sentence.</summary>
        public string Message { get; internal set; } = string.Empty;

        /// <summary>Ids of anything the operation created.</summary>
        public IReadOnlyList<long> Produced { get; internal set; } = Array.Empty<long>();

        /// <summary>Structured values the operation returned.</summary>
        public JsonElement Data { get; internal set; }

        /// <summary>A number from <see cref="Data"/>, or null if it is absent.</summary>
        public double? Number(string name)
        {
            if (Data.ValueKind == JsonValueKind.Object
                && Data.TryGetProperty(name, out JsonElement value)
                && value.ValueKind == JsonValueKind.Number)
            {
                return value.GetDouble();
            }
            return null;
        }

        /// <summary>Anything the conversion could not carry.</summary>
        public IReadOnlyList<string> Warnings
        {
            get
            {
                var warnings = new List<string>();
                if (Data.ValueKind == JsonValueKind.Object
                    && Data.TryGetProperty("warnings", out JsonElement list)
                    && list.ValueKind == JsonValueKind.Array)
                {
                    foreach (JsonElement item in list.EnumerateArray())
                    {
                        warnings.Add(item.GetString() ?? string.Empty);
                    }
                }
                return warnings;
            }
        }

        public override string ToString() => Message;
    }

    /// <summary>
    /// A live document.
    /// </summary>
    /// <remarks>
    /// Not thread-safe: one world per thread, or your own lock. Dispose it, or
    /// let the finaliser do it late — the document is freed by Rust either way,
    /// but a host that opens one per import will notice the difference.
    /// </remarks>
    public sealed class World : IDisposable
    {
        private IntPtr handle;

        /// <summary>The engine's version.</summary>
        public static string Version
        {
            get
            {
                try
                {
                    return Marshal.PtrToStringAnsi(Native.iron_version()) ?? "unknown";
                }
                catch (DllNotFoundException e)
                {
                    throw new EngineFailureException(
                        "the IronGeometryConverter library could not be found. Build it with " +
                        "`cargo build --release -p iron-ffi` and place irongeometryconverter.dll " +
                        "beside this assembly or on the PATH.", e);
                }
            }
        }

        /// <param name="sandboxed">
        /// Refuse filesystem access, and omit the file operations from the
        /// advertised ontology.
        /// </param>
        public World(bool sandboxed = false)
        {
            try
            {
                handle = sandboxed ? Native.iron_world_new_sandboxed() : Native.iron_world_new();
            }
            catch (DllNotFoundException e)
            {
                throw new EngineFailureException(
                    "the IronGeometryConverter library could not be found. Build it with " +
                    "`cargo build --release -p iron-ffi` and place irongeometryconverter.dll " +
                    "beside this assembly or on the PATH.", e);
            }

            if (handle == IntPtr.Zero)
            {
                throw new EngineFailureException("the engine could not allocate a world");
            }
        }

        public void Dispose()
        {
            if (handle != IntPtr.Zero)
            {
                Native.iron_world_free(handle);
                handle = IntPtr.Zero;
            }
            GC.SuppressFinalize(this);
        }

        ~World() => Dispose();

        /// <summary>Read a string the engine returned, and release it.</summary>
        private static string TakeString(IntPtr pointer)
        {
            if (pointer == IntPtr.Zero)
            {
                throw new EngineFailureException("the engine returned no response");
            }
            try
            {
                // UTF-8 explicitly: PtrToStringAnsi would mangle anything
                // outside the current code page, which includes most part names
                // outside English.
                int length = 0;
                while (Marshal.ReadByte(pointer, length) != 0)
                {
                    length++;
                }
                var bytes = new byte[length];
                Marshal.Copy(pointer, bytes, 0, length);
                return Encoding.UTF8.GetString(bytes);
            }
            finally
            {
                Native.iron_string_free(pointer);
            }
        }

        /// <summary>Send a raw request object and return the raw response.</summary>
        public JsonElement Request(string requestJson)
        {
            if (handle == IntPtr.Zero)
            {
                throw new EngineFailureException("this world has been disposed");
            }

            // NUL-terminated UTF-8, which is what the ABI expects.
            byte[] encoded = Encoding.UTF8.GetBytes(requestJson + "\0");
            string response = TakeString(Native.iron_call(handle, encoded));
            return JsonDocument.Parse(response).RootElement.Clone();
        }

        /// <summary>Run one operation, with arguments as a JSON object.</summary>
        /// <exception cref="RefusedException">The engine declined; change the arguments.</exception>
        /// <exception cref="EngineFailureException">The engine broke.</exception>
        public Result Call(string operation, string argumentsJson = "{}")
        {
            JsonElement response = Request(
                $"{{\"name\":{JsonSerializer.Serialize(operation)},\"arguments\":{argumentsJson}}}");

            if (response.TryGetProperty("error", out JsonElement error))
            {
                throw new EngineFailureException(
                    error.TryGetProperty("message", out JsonElement m) ? m.GetString() ?? "" : "unknown error");
            }

            JsonElement result = response.GetProperty("result");
            string status = result.TryGetProperty("status", out JsonElement s) ? s.GetString() ?? "" : "";
            string message = TextOf(result);

            switch (status)
            {
                case "refused":
                    throw new RefusedException(message);
                case "failed":
                    throw new EngineFailureException(message);
            }

            var produced = new List<long>();
            if (result.TryGetProperty("produced", out JsonElement ids) && ids.ValueKind == JsonValueKind.Array)
            {
                foreach (JsonElement id in ids.EnumerateArray())
                {
                    produced.Add(id.GetInt64());
                }
            }

            return new Result
            {
                Message = message,
                Produced = produced,
                Data = result.TryGetProperty("data", out JsonElement data) ? data.Clone() : default,
            };
        }

        /// <summary>The engine's ontology: every operation, with its schema.</summary>
        public JsonElement Describe()
        {
            if (handle == IntPtr.Zero)
            {
                throw new EngineFailureException("this world has been disposed");
            }
            return JsonDocument.Parse(TakeString(Native.iron_describe(handle))).RootElement.Clone();
        }

        /// <summary>The names of every operation this world offers.</summary>
        public IReadOnlyList<string> Operations()
        {
            var names = new List<string>();
            if (Describe().TryGetProperty("tools", out JsonElement tools))
            {
                foreach (JsonElement tool in tools.EnumerateArray())
                {
                    names.Add(tool.GetProperty("name").GetString() ?? "");
                }
            }
            return names;
        }

        // -- the tasks both hosts need ------------------------------------

        /// <summary>Read a file, letting it declare its own units where it can.</summary>
        public Result Load(string path, string? assumeFrame = null)
        {
            string arguments = assumeFrame == null
                ? $"{{\"path\":{JsonSerializer.Serialize(path)}}}"
                : $"{{\"path\":{JsonSerializer.Serialize(path)},\"assume_frame\":{JsonSerializer.Serialize(assumeFrame)}}}";
            return Call("import", arguments);
        }

        public Result Save(string path) =>
            Call("export", $"{{\"path\":{JsonSerializer.Serialize(path)}}}");

        /// <summary>
        /// Re-express the document in another program's convention, converting
        /// units and handedness together.
        /// </summary>
        public Result ToFrame(string frame) =>
            Call("convert_frame", $"{{\"frame\":{JsonSerializer.Serialize(frame)}}}");

        /// <summary>Adapt the geometry for <c>rendering</c>, <c>printing</c> or <c>simulation</c>.</summary>
        public Result PrepareFor(string target) =>
            Call("prepare_for", $"{{\"target\":{JsonSerializer.Serialize(target)}}}");

        public Result Measure(long mesh) => Call("measure", $"{{\"mesh\":{mesh}}}");

        public Result Inspect(long mesh) => Call("inspect_mesh", $"{{\"mesh\":{mesh}}}");

        /// <summary>The ids of the meshes currently in the document.</summary>
        public IReadOnlyList<long> MeshIds()
        {
            var ids = new List<long>();
            JsonElement observation = Request("{\"method\":\"observe\"}").GetProperty("result");
            if (observation.TryGetProperty("instances", out JsonElement instances)
                && instances.TryGetProperty("mesh", out JsonElement meshes))
            {
                foreach (JsonElement mesh in meshes.EnumerateArray())
                {
                    ids.Add(mesh.GetProperty("id").GetInt64());
                }
            }
            return ids;
        }

        public bool Undo() =>
            Request("{\"method\":\"undo\"}").GetProperty("result").GetProperty("undone").GetBoolean();

        /// <summary>
        /// Convert a file straight from one format to another.
        /// </summary>
        /// <remarks>
        /// The whole task in one call, which is what both add-ins' menu items
        /// do. Returns the export's message, including whatever the target
        /// format could not carry.
        /// </remarks>
        public static Result Convert(string input, string output, string? frame = null, string? prepare = null)
        {
            using var world = new World();
            world.Load(input);
            if (prepare != null)
            {
                world.PrepareFor(prepare);
            }
            if (frame != null)
            {
                world.ToFrame(frame);
            }
            return world.Save(output);
        }

        /// <summary>The human-readable text out of an MCP-shaped result.</summary>
        private static string TextOf(JsonElement result)
        {
            if (result.TryGetProperty("content", out JsonElement content)
                && content.ValueKind == JsonValueKind.Array)
            {
                foreach (JsonElement item in content.EnumerateArray())
                {
                    if (item.TryGetProperty("type", out JsonElement type)
                        && type.GetString() == "text"
                        && item.TryGetProperty("text", out JsonElement text))
                    {
                        return text.GetString() ?? string.Empty;
                    }
                }
            }
            return result.ToString();
        }
    }

    /// <summary>Shared helpers for the host add-ins.</summary>
    public static class Hosts
    {
        /// <summary>SolidWorks works in millimetres, Z-up, right-handed.</summary>
        public const string SolidWorksFrame = "cad_mm";

        /// <summary>AutoCAD's model space is unitless unless the drawing says otherwise.</summary>
        public const string AutoCadFrame = "cad_mm";

        /// <summary>
        /// The frame a file extension implies as a destination.
        /// </summary>
        /// <remarks>
        /// A runtime format has a convention of its own; a CAD format does not,
        /// so it keeps the host's.
        /// </remarks>
        public static string FrameForExtension(string path, string hostFrame)
        {
            string extension = Path.GetExtension(path).ToLowerInvariant();
            switch (extension)
            {
                case ".glb":
                case ".gltf":
                    return "gltf";
                case ".usda":
                case ".usd":
                    return "isaac_sim";
                default:
                    return hostFrame;
            }
        }
    }
}

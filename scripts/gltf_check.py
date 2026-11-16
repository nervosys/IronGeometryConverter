"""Independent glTF 2.0 structural checker (stdlib only).

Written from the specification, not from the Rust writer, so that the two do
not share mistakes. Checks what the Khronos validator would report as errors
for the subset of glTF the engine writes, plus a few warnings.

usage: python -I scripts/gltf_check.py FILE...
exit status 1 if any file has an error.
"""
import base64
import json
import math
import struct
import sys

COMPONENT = {5120: ("b", 1), 5121: ("B", 1), 5122: ("h", 2), 5123: ("H", 2), 5125: ("I", 4), 5126: ("f", 4)}
WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT2": 4, "MAT3": 9, "MAT4": 16}
TOP_ARRAYS = ["accessors", "animations", "buffers", "bufferViews", "cameras", "images", "materials",
              "meshes", "nodes", "samplers", "scenes", "skins", "textures", "extensionsUsed", "extensionsRequired"]


def load(path):
    data = open(path, "rb").read()
    if data[:4] == b"glTF":
        errors = []
        version, length = struct.unpack_from("<II", data, 4)
        if version != 2:
            errors.append(f"GLB version {version}")
        if length != len(data):
            errors.append(f"GLB header length {length} != file length {len(data)}")
        at, chunks = 12, []
        while at + 8 <= len(data):
            clen, ctype = struct.unpack_from("<II", data, at)
            if clen % 4:
                errors.append(f"chunk at {at} length {clen} not 4-aligned")
            chunks.append((ctype, data[at + 8: at + 8 + clen]))
            at += 8 + clen
        if not chunks or chunks[0][0] != 0x4E4F534A:
            errors.append("first chunk is not JSON")
        doc = json.loads(chunks[0][1].decode("utf-8"))
        if chunks[0][1].rstrip(b" ") != chunks[0][1].rstrip(b" \x00"):
            errors.append("JSON chunk padded with something other than spaces")
        bin_chunk = next((c for t, c in chunks[1:] if t == 0x004E4942), None)
        return doc, bin_chunk, errors
    return json.loads(data.decode("utf-8")), None, []


def check(path):
    doc, bin_chunk, errors = load(path)
    warnings = []
    err = errors.append
    warn = warnings.append

    if doc.get("asset", {}).get("version") != "2.0":
        err("asset.version is not 2.0")
    for key in TOP_ARRAYS:
        if key in doc and (not isinstance(doc[key], list) or len(doc[key]) == 0):
            err(f"top-level `{key}` is empty")

    def n(key):
        return len(doc.get(key, []))

    def ref(kind, i, where):
        if not isinstance(i, int) or i < 0 or i >= n(kind):
            err(f"{where} refers to {kind}[{i}], which does not exist")
            return False
        return True

    # buffers
    buffers = []
    for i, b in enumerate(doc.get("buffers", [])):
        uri = b.get("uri")
        if uri is None:
            if i != 0 or bin_chunk is None:
                err(f"buffer {i} has no uri and no GLB BIN chunk")
                buffers.append(b"")
                continue
            data = bin_chunk
            if not (b["byteLength"] <= len(data) <= b["byteLength"] + 3):
                err(f"buffer 0 byteLength {b['byteLength']} vs BIN chunk {len(data)}")
        elif uri.startswith("data:"):
            data = base64.b64decode(uri.split(",", 1)[1])
            if len(data) != b["byteLength"]:
                err(f"buffer {i} byteLength {b['byteLength']} != data {len(data)}")
        else:
            warn(f"buffer {i} external uri {uri} not checked")
            data = b""
        if b.get("byteLength", 0) < 1:
            err(f"buffer {i} byteLength < 1")
        buffers.append(data)

    for i, v in enumerate(doc.get("bufferViews", [])):
        if not ref("buffers", v.get("buffer"), f"bufferView {i}"):
            continue
        off, length = v.get("byteOffset", 0), v.get("byteLength", 0)
        if length < 1:
            err(f"bufferView {i} byteLength < 1")
        if off + length > doc["buffers"][v["buffer"]]["byteLength"]:
            err(f"bufferView {i} extends past its buffer")
        stride = v.get("byteStride")
        if stride is not None and (stride < 4 or stride > 252 or stride % 4):
            err(f"bufferView {i} byteStride {stride} invalid")
        if v.get("target") not in (None, 34962, 34963):
            err(f"bufferView {i} target invalid")

    decoded = {}

    def read_accessor(i):
        if i in decoded:
            return decoded[i]
        a = doc["accessors"][i]
        fmt, size = COMPONENT[a["componentType"]]
        width = WIDTH[a["type"]]
        count = a["count"]
        if a.get("type", "").startswith("MAT"):
            raise SystemExit("matrix accessors not handled by this checker")
        if "bufferView" not in a:
            rows = [[0.0] * width for _ in range(count)]
        else:
            v = doc["bufferViews"][a["bufferView"]]
            buf = buffers[v["buffer"]]
            elem = size * width
            stride = v.get("byteStride", elem)
            start = v.get("byteOffset", 0) + a.get("byteOffset", 0)
            if start % size:
                err(f"accessor {i} offset {start} not aligned to {size}")
            if count and a.get("byteOffset", 0) + (count - 1) * stride + elem > v["byteLength"]:
                err(f"accessor {i} reads past bufferView {a['bufferView']}")
                rows = []
            else:
                rows = [list(struct.unpack_from("<" + fmt * width, buf, start + r * stride)) for r in range(count)]
        decoded[i] = rows
        return rows

    for i, a in enumerate(doc.get("accessors", [])):
        if a.get("componentType") not in COMPONENT:
            err(f"accessor {i} componentType invalid")
            continue
        if a.get("type") not in WIDTH:
            err(f"accessor {i} type invalid")
            continue
        if a.get("count", 0) < 1:
            err(f"accessor {i} count < 1")
        if "bufferView" in a and not ref("bufferViews", a["bufferView"], f"accessor {i}"):
            continue
        rows = read_accessor(i)
        for r in rows:
            for x in r:
                if isinstance(x, float) and not math.isfinite(x):
                    err(f"accessor {i} holds a non-finite value")
                    break
        if "min" in a or "max" in a:
            w = WIDTH[a["type"]]
            mins = [min(r[k] for r in rows) for k in range(w)] if rows else []
            maxs = [max(r[k] for r in rows) for k in range(w)] if rows else []
            if a.get("min") != mins and [float(x) for x in a.get("min", [])] != mins:
                err(f"accessor {i} min {a.get('min')} != actual {mins}")
            if a.get("max") != maxs and [float(x) for x in a.get("max", [])] != maxs:
                err(f"accessor {i} max {a.get('max')} != actual {maxs}")

    # meshes
    for mi, m in enumerate(doc.get("meshes", [])):
        prims = m.get("primitives", [])
        if not prims:
            err(f"mesh {mi} has no primitives")
        for pi, p in enumerate(prims):
            where = f"mesh {mi} primitive {pi}"
            attrs = p.get("attributes", {})
            if "POSITION" not in attrs:
                warn(f"{where} has no POSITION")
            counts = set()
            sets = {"TEXCOORD": [], "COLOR": []}
            for name, acc in attrs.items():
                if not ref("accessors", acc, f"{where} {name}"):
                    continue
                a = doc["accessors"][acc]
                counts.add(a["count"])
                if a.get("bufferView") is not None and doc["bufferViews"][a["bufferView"]].get("target") == 34963:
                    err(f"{where} {name} uses an ELEMENT_ARRAY_BUFFER view")
                expected = {"POSITION": ["VEC3"], "NORMAL": ["VEC3"], "TANGENT": ["VEC4"]}
                if name in expected and a["type"] not in expected[name]:
                    err(f"{where} {name} has type {a['type']}")
                if name == "POSITION" and ("min" not in a or "max" not in a):
                    err(f"{where} POSITION accessor lacks min/max")
                if name in ("POSITION", "NORMAL", "TANGENT") and a["componentType"] != 5126:
                    err(f"{where} {name} is not float (needs KHR_mesh_quantization)")
                if name.startswith("TEXCOORD_"):
                    sets["TEXCOORD"].append(int(name.split("_")[1]))
                    if a["type"] != "VEC2":
                        err(f"{where} {name} is not VEC2")
                elif name.startswith("COLOR_"):
                    sets["COLOR"].append(int(name.split("_")[1]))
                    if a["type"] not in ("VEC3", "VEC4"):
                        err(f"{where} {name} is not VEC3/VEC4")
                elif name not in ("POSITION", "NORMAL", "TANGENT") and not name.startswith(("JOINTS_", "WEIGHTS_", "_")):
                    err(f"{where} attribute {name} is neither a semantic nor `_`-prefixed")
                if name == "NORMAL":
                    for r in read_accessor(acc):
                        if abs(math.sqrt(sum(x * x for x in r)) - 1.0) > 5e-4:
                            warn(f"{where} NORMAL not unit length")
                            break
            for kind, nums in sets.items():
                if sorted(nums) != list(range(len(nums))):
                    err(f"{where} {kind}_n sets {sorted(nums)} are not 0..n contiguous")
            if len(counts) > 1:
                err(f"{where} attribute counts differ: {sorted(counts)}")
            mode = p.get("mode", 4)
            if mode not in range(7):
                err(f"{where} mode {mode} invalid")
            if "material" in p:
                ref("materials", p["material"], where)
            if "indices" in p and ref("accessors", p["indices"], f"{where} indices"):
                a = doc["accessors"][p["indices"]]
                if a["type"] != "SCALAR" or a["componentType"] not in (5121, 5123, 5125):
                    err(f"{where} indices accessor is not unsigned scalar")
                if a.get("bufferView") is not None and doc["bufferViews"][a["bufferView"]].get("byteStride"):
                    err(f"{where} indices view has a byteStride")
                vertex_count = next(iter(counts)) if counts else 0
                idx = [r[0] for r in read_accessor(p["indices"])]
                if any(x >= vertex_count for x in idx):
                    err(f"{where} has an index past {vertex_count} vertices")
                if mode == 4 and len(idx) % 3:
                    err(f"{where} triangle index count {len(idx)} not a multiple of 3")
            elif mode == 4 and counts and next(iter(counts)) % 3:
                err(f"{where} unindexed triangle vertex count not a multiple of 3")

    # nodes: forest, references
    parents = {}
    for i, node in enumerate(doc.get("nodes", [])):
        if "mesh" in node:
            ref("meshes", node["mesh"], f"node {i}")
        if "matrix" in node and any(k in node for k in ("translation", "rotation", "scale")):
            err(f"node {i} has both matrix and TRS")
        if "rotation" in node:
            q = node["rotation"]
            if abs(math.sqrt(sum(x * x for x in q)) - 1.0) > 1e-5:
                err(f"node {i} rotation is not a unit quaternion")
        for c in node.get("children", []):
            if ref("nodes", c, f"node {i} children"):
                if c in parents:
                    err(f"node {c} has two parents")
                if c == i:
                    err(f"node {i} is its own child")
                parents[c] = i
    for i in range(n("nodes")):
        seen, cur = set(), i
        while cur in parents:
            if cur in seen:
                err(f"node {i} is on a cycle")
                break
            seen.add(cur)
            cur = parents[cur]
    if "scene" in doc:
        ref("scenes", doc["scene"], "scene")
    for si, s in enumerate(doc.get("scenes", [])):
        if "nodes" in s and not s["nodes"]:
            err(f"scene {si} has an empty nodes list")
        for r in s.get("nodes", []):
            if ref("nodes", r, f"scene {si}") and r in parents:
                err(f"scene {si} lists node {r}, which has a parent")

    # materials and textures
    for mi, m in enumerate(doc.get("materials", [])):
        pbr = m.get("pbrMetallicRoughness", {})
        for k in ("metallicFactor", "roughnessFactor"):
            if k in pbr and not 0 <= pbr[k] <= 1:
                err(f"material {mi} {k} out of [0,1]")
        for x in pbr.get("baseColorFactor", []) + m.get("emissiveFactor", []):
            if not 0 <= x <= 1:
                err(f"material {mi} colour factor {x} out of [0,1]")
        for ext in m.get("extensions", {}):
            if ext not in doc.get("extensionsUsed", []):
                err(f"material {mi} uses {ext}, missing from extensionsUsed")
        if m.get("alphaMode", "OPAQUE") not in ("OPAQUE", "MASK", "BLEND"):
            err(f"material {mi} alphaMode invalid")
        if "alphaCutoff" in m and m.get("alphaMode") != "MASK":
            err(f"material {mi} alphaCutoff without MASK")
        for info in [pbr.get("baseColorTexture"), pbr.get("metallicRoughnessTexture"), m.get("normalTexture"),
                     m.get("occlusionTexture"), m.get("emissiveTexture")]:
            if info is not None:
                ref("textures", info.get("index"), f"material {mi} texture")
    for ti, t in enumerate(doc.get("textures", [])):
        if "source" in t:
            ref("images", t["source"], f"texture {ti}")
    for ii, im in enumerate(doc.get("images", [])):
        if ("uri" in im) == ("bufferView" in im):
            err(f"image {ii} needs exactly one of uri / bufferView")
        if " " in im.get("uri", ""):
            err(f"image {ii} uri is not percent-encoded")

    return errors, warnings


def main():
    bad = 0
    for path in sys.argv[1:]:
        errors, warnings = check(path)
        status = "OK " if not errors else "ERR"
        print(f"{status} {path}: {len(errors)} error(s), {len(warnings)} warning(s)")
        for e in errors[:12]:
            print("    error:", e)
        for w in sorted(set(warnings))[:4]:
            print("    warn: ", w)
        bad += bool(errors)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()

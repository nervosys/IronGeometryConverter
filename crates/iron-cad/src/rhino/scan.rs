//! The archive's tables: the header, the units, the layers, the materials,
//! the instance definitions and the object records with their attributes.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `container.rs` (the header and the
//! scan of the tables), `objects.rs` (`parse_object_record`,
//! `parse_attributes`: the fixed layout of major 1 and the tagged items of
//! major 2, in ascending order), `settings.rs` (`parse_units_reader`,
//! `parse_layer`, the unit table), `presentation.rs` (`parse_material`,
//! `component`) and `instances.rs` (`parse_v5`, `parse_v6`,
//! `model_component`, `parse_reference`).
//!
//! Changes from cadmpeg: only what the model needs is read (no linetypes,
//! groups, views, notes, history, user data or render settings); the
//! attributes are read as far as the material source and no further; no
//! checksum is verified; a record that cannot be read is counted and left
//! out where cadmpeg would diagnose it; version 1 archives (a different
//! grammar, cadmpeg `legacy.rs`) and the materials of version 2 and 3
//! archives (which keep their index after the textures) are not read.

use super::wire::*;
use std::ops::Range;

pub const LAYER: Uuid = uuid(
    0x9580_9813,
    0xe985,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const MATERIAL: Uuid = uuid(
    0x60b5_dbbc,
    0xe660,
    0x11d3,
    [0xbf, 0xe4, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const INSTANCE_DEFINITION: Uuid = uuid(
    0x26f8_bff6,
    0x2618,
    0x417f,
    [0xa1, 0x58, 0x15, 0x3d, 0x64, 0xa9, 0x49, 0x89],
);
pub const INSTANCE_REFERENCE: Uuid = uuid(
    0xf9cf_b638,
    0xb9d4,
    0x4340,
    [0x87, 0xe3, 0xc5, 0x6e, 0x78, 0x65, 0xd9, 0x6a],
);

/// The most members one instance definition may list.
const MAX_MEMBERS: usize = 1 << 20;

/// The units of the model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Units {
    pub code: i32,
    /// Metres per unit of a custom unit.
    pub custom_metres: Option<f64>,
}

impl Units {
    /// Millimetres per unit, or `None` when the file says no unit.
    pub fn mm_per_unit(&self) -> Option<f64> {
        let mm = match self.code {
            1 => 0.001,
            2 => 1.0,
            3 => 10.0,
            4 => 1000.0,
            5 => 1.0e6,
            6 => 2.54e-5,
            7 => 0.0254,
            8 => 25.4,
            9 => 304.8,
            10 => 1_609_344.0,
            11 => self.custom_metres? * 1000.0,
            12 => 1.0e-7,
            13 => 1.0e-6,
            14 => 100.0,
            15 => 1.0e4,
            16 => 1.0e5,
            17 => 1.0e9,
            18 => 1.0e12,
            19 => 914.4,
            20 => 25.4 / 72.0,
            21 => 25.4 / 6.0,
            22 => 1_852_000.0,
            23 => 1.495_978_707e14,
            24 => 9.460_730_472_580_8e18,
            25 => 3.085_677_581_491_4e19,
            _ => return None,
        };
        (mm.is_finite() && mm > 0.0).then_some(mm)
    }

    pub fn name(&self) -> &'static str {
        match self.code {
            0 => "none",
            1 => "micrometres",
            2 => "millimetres",
            3 => "centimetres",
            4 => "metres",
            5 => "kilometres",
            6 => "microinches",
            7 => "mils",
            8 => "inches",
            9 => "feet",
            10 => "miles",
            11 => "custom",
            12 => "angstroms",
            13 => "nanometres",
            14 => "decimetres",
            15 => "dekametres",
            16 => "hectometres",
            17 => "megametres",
            18 => "gigametres",
            19 => "yards",
            20 => "printer points",
            21 => "printer picas",
            22 => "nautical miles",
            23 => "astronomical units",
            24 => "light years",
            25 => "parsecs",
            255 => "unset",
            _ => "unknown",
        }
    }
}

#[derive(Debug, Clone)]
pub struct Layer {
    pub index: i32,
    pub id: Uuid,
    pub parent: Uuid,
    pub name: String,
    pub colour: [u8; 4],
    pub visible: bool,
    pub material: i32,
}

#[derive(Debug, Clone)]
pub struct Material {
    pub index: i32,
    pub diffuse: [u8; 4],
    pub transparency: f64,
}

/// The attributes of an object that decide how it looks and where it goes.
#[derive(Debug, Clone)]
pub struct Attrs {
    pub id: Uuid,
    pub layer: i32,
    pub material: i32,
    pub colour: [u8; 4],
    pub visible: bool,
    /// 0 layer, 1 object, 2 material, 3 parent.
    pub colour_source: u8,
    /// 0 layer, 1 object, 3 parent.
    pub material_source: u8,
    pub mode: u8,
    pub name: String,
}

impl Attrs {
    fn new(id: Uuid, layer: i32) -> Self {
        Self {
            id,
            layer,
            material: -1,
            colour: [0; 4],
            visible: true,
            colour_source: 0,
            material_source: 0,
            mode: 0,
            name: String::new(),
        }
    }
    /// Whether the object is a member of an instance definition, which is
    /// drawn through its instances and not on its own.
    pub fn is_definition_member(&self) -> bool {
        self.mode & 0x0f == 3
    }
}

/// One record of the object table.
#[derive(Debug, Clone)]
pub struct Object {
    pub class: Class,
    pub attrs: Option<Attrs>,
}

#[derive(Debug, Clone)]
pub struct Definition {
    pub id: Uuid,
    pub members: Vec<Uuid>,
    pub name: String,
}

/// What a scan found.
#[derive(Debug, Default)]
pub struct Archive {
    pub version: u32,
    pub writer: Option<i64>,
    pub units: Option<Units>,
    pub layers: Vec<Layer>,
    pub materials: Vec<Material>,
    pub objects: Vec<Object>,
    pub definitions: Vec<Definition>,
    /// Records that could not be read, by what they were.
    pub damaged: Vec<String>,
}

/// The archive version word of a header, or why it is not a 3dm file.
pub fn header(data: &[u8]) -> R<u32> {
    const MAGIC: &[u8] = b"3D Geometry File Format ";
    if data.len() < 32 || &data[..24] != MAGIC {
        return Err("not a 3dm file: the header is missing".into());
    }
    let field = std::str::from_utf8(&data[24..32])
        .map_err(|_| "the archive version is not text".to_string())?
        .trim();
    let v: u32 = field
        .parse()
        .map_err(|_| format!("the archive version `{field}` is not a number"))?;
    match v {
        1 => Err("3dm version 1 archives (a different grammar) are not read".into()),
        2..=5 | 50 | 60 | 70 | 80 | 90 => Ok(v),
        _ => Err(format!("3dm archive version {v} is not read")),
    }
}

/// Read the tables of an archive.
pub fn scan(data: &[u8]) -> R<Archive> {
    let version = header(data)?;
    let ar = Ar { version };
    let mut out = Archive {
        version,
        ..Archive::default()
    };
    let mut pos = 32;
    while pos < data.len() {
        let c = match chunk_at(data, pos, data.len(), ar) {
            Ok(c) => c,
            Err(e) => {
                if out.objects.is_empty() && out.layers.is_empty() {
                    return Err(format!("the archive is damaged: {e}"));
                }
                out.damaged.push(format!("the rest of the archive: {e}"));
                break;
            }
        };
        if c.typecode == ENDOFFILE {
            break;
        }
        if !c.short {
            match c.typecode {
                TABLE_PROPERTIES
                | TABLE_SETTINGS
                | TABLE_MATERIAL
                | TABLE_LAYER
                | TABLE_OBJECT
                | TABLE_INSTANCE_DEFINITION => table(data, ar, &c, &mut out),
                _ => {}
            }
        }
        pos = c.next;
    }
    Ok(out)
}

fn table(data: &[u8], ar: Ar, t: &Chunk, out: &mut Archive) {
    let mut pos = t.body.start;
    while pos < t.body.end {
        let r = match chunk_at(data, pos, t.body.end, ar) {
            Ok(r) => r,
            Err(e) => {
                out.damaged.push(format!("a table record: {e}"));
                return;
            }
        };
        pos = r.next;
        if r.typecode == ENDOFTABLE {
            return;
        }
        let what = match (t.typecode, r.typecode) {
            (TABLE_PROPERTIES, WRITER_VERSION) => {
                out.writer = Some(r.value);
                continue;
            }
            (TABLE_SETTINGS, REC_UNITS) => {
                match units(data, &r) {
                    Ok(u) => out.units = Some(u),
                    Err(e) => out.damaged.push(format!("the units: {e}")),
                }
                continue;
            }
            (TABLE_LAYER, REC_LAYER) => "a layer",
            (TABLE_MATERIAL, REC_MATERIAL) => "a material",
            (TABLE_OBJECT, REC_OBJECT) => "an object",
            (TABLE_INSTANCE_DEFINITION, REC_INSTANCE_DEFINITION) => "an instance definition",
            _ => continue,
        };
        let env = Env {
            data,
            ar,
            scale: 1.0,
            writer: out.writer,
        };
        let done = match t.typecode {
            TABLE_LAYER => layer(&env, &r).map(|l| out.layers.push(l)),
            TABLE_MATERIAL => material(&env, &r).map(|m| out.materials.push(m)),
            TABLE_OBJECT => object(&env, &r).map(|o| out.objects.push(o)),
            _ => definition(&env, &r).map(|d| out.definitions.push(d)),
        };
        if let Err(e) = done {
            out.damaged
                .push(format!("{what} at offset {}: {e}", r.start));
        }
    }
}

fn units(data: &[u8], rec: &Chunk) -> R<Units> {
    let mut rd = Rd::new(data, rec.body.clone())?;
    let version = rd.i32()?;
    let legacy = version == 1;
    if !legacy && !(100..200).contains(&version) {
        return Err("an unsupported units version".into());
    }
    let code = rd.i32()?;
    rd.f64()?;
    rd.skip(16)?;
    if !legacy && version >= 101 {
        rd.skip(8)?;
    }
    let custom_metres = if !legacy && version >= 102 {
        let s = rd.f64()?;
        let _ = rd.utf16();
        (s > 0.0).then_some(s)
    } else {
        None
    };
    Ok(Units {
        code,
        custom_metres,
    })
}

fn layer(env: &Env<'_>, rec: &Chunk) -> R<Layer> {
    let (class, _) = class_at(env.data, rec.body.start, rec.body.end, env.ar)?;
    if class.id != LAYER {
        return Err("the class is not a layer".into());
    }
    let mut rd = Rd::new(env.data, class.data)?;
    let (major, minor) = packed(&mut rd)?;
    if major != 1 || minor > 15 {
        return Err("an unsupported layer version".into());
    }
    let mode = rd.i32()?;
    let index = rd.i32()?;
    rd.i32()?;
    let material = rd.i32()?;
    rd.i32()?;
    let colour: [u8; 4] = rd.array()?;
    rd.skip(2 + 2 + 8 + 8)?;
    let name = rd.utf16()?;
    let mut l = Layer {
        index,
        id: [0; 16],
        parent: [0; 16],
        name,
        colour,
        visible: mode != 1,
        material,
    };
    // The rest is optional: a layer without it is still a layer.
    let _ = (|| -> R<()> {
        if minor >= 1 {
            l.visible = rd.bool()?;
        }
        if minor >= 2 {
            rd.i32()?;
        }
        if minor >= 3 {
            rd.skip(4 + 8)?;
        }
        if minor >= 4 {
            rd.u8()?;
        }
        if minor >= 5 {
            l.id = rd.uuid()?;
        }
        if minor >= 6 && env.writer.is_some_and(|w| w > 200_505_110) {
            l.parent = rd.uuid()?;
        }
        Ok(())
    })();
    Ok(l)
}

/// The identity of a model component, status coded: serial number, id, type,
/// index, name, each present, absent or defaulted.
fn component(env: &Env<'_>, rd: &mut Rd<'_>) -> R<(Option<i32>, Uuid, String)> {
    let c = chunk_at(env.data, rd.pos(), rd.end(), env.ar)?;
    if !matches!(c.typecode, MODEL_ATTRIBUTES | ANONYMOUS) || c.short {
        return Err("model component attributes are missing".into());
    }
    let mut v = Rd::new(env.data, c.body.clone())?;
    let (major, minor) = (v.i32()?, v.i32()?);
    if major != 1 || minor < 0 {
        return Err("an unsupported model component version".into());
    }
    let (mut index, mut id, mut name) = (None, [0u8; 16], String::new());
    if c.typecode == ANONYMOUS {
        let bits = v.u32()?;
        if bits & 1 != 0 {
            id = v.uuid()?;
        }
        if bits & 2 != 0 {
            v.skip(16)?;
        }
        if bits & 4 != 0 {
            index = Some(v.i32()?);
        }
        if bits & 8 != 0 {
            name = v.utf16()?;
        }
    } else {
        if v.u8()? == 1 {
            v.skip(12)?;
        }
        if v.u8()? == 1 {
            id = v.uuid()?;
        }
        if v.u8()? == 1 {
            v.skip(4)?;
        }
        if v.u8()? == 1 {
            index = Some(v.i32()?);
        }
        if v.u8()? == 1 {
            name = v.utf16()?;
        }
    }
    rd.skip(c.next - rd.pos())?;
    Ok((index, id, name))
}

fn material(env: &Env<'_>, rec: &Chunk) -> R<Material> {
    if matches!(env.ar.version, 2 | 3) {
        return Err("the materials of version 2 and 3 archives are not read".into());
    }
    let (class, _) = class_at(env.data, rec.body.start, rec.body.end, env.ar)?;
    if class.id != MATERIAL {
        return Err("the class is not a material".into());
    }
    let framed = env.data.get(class.data.start).copied() == Some(0);
    let (mut rd, index) = if framed {
        let c = chunk_at(env.data, class.data.start, class.data.end, env.ar)?;
        if c.typecode != ANONYMOUS || c.short {
            return Err("a material without its anonymous chunk".into());
        }
        let mut rd = Rd::new(env.data, c.body)?;
        let (major, minor) = (rd.i32()?, rd.i32()?);
        if major != 1 || minor < 0 {
            return Err("an unsupported material version".into());
        }
        let (index, _, _) = component(env, &mut rd)?;
        (rd, index.unwrap_or(-1))
    } else {
        let mut outer = Rd::new(env.data, class.data.clone())?;
        if outer.u8()? != 0x20 {
            return Err("an unsupported material outer version".into());
        }
        let c = chunk_at(env.data, outer.pos(), outer.end(), env.ar)?;
        let mut rd = Rd::new(env.data, c.body)?;
        let (major, minor) = (rd.i32()?, rd.i32()?);
        if major != 1 || minor < 0 {
            return Err("an unsupported material version".into());
        }
        rd.uuid()?;
        let index = rd.i32()?;
        rd.utf16()?;
        (rd, index)
    };
    rd.uuid()?;
    rd.skip(4)?;
    let diffuse: [u8; 4] = rd.array()?;
    rd.skip(4 * 4)?;
    rd.skip(24)?;
    let transparency = rd.f64()?;
    Ok(Material {
        index,
        diffuse,
        transparency: transparency.clamp(0.0, 1.0),
    })
}

fn object(env: &Env<'_>, rec: &Chunk) -> R<Object> {
    let mut pos = rec.body.start;
    let mut class = None;
    let mut attrs = None;
    while pos < rec.body.end {
        let c = chunk_at(env.data, pos, rec.body.end, env.ar)?;
        match c.typecode {
            0x8200_0071 => {}
            CLASS => {
                let (k, _) = class_at(env.data, pos, rec.body.end, env.ar)?;
                class = Some(k);
            }
            0x0200_8072 if !c.short => attrs = attributes(env, c.body.clone()).ok(),
            0x8200_007f => break,
            _ => {}
        }
        pos = c.next;
    }
    Ok(Object {
        class: class.ok_or("an object record without its class")?,
        attrs,
    })
}

/// The attributes of an object, as far as its material source.
pub fn attributes(env: &Env<'_>, body: Range<usize>) -> R<Attrs> {
    let mut rd = Rd::new(env.data, body)?;
    let (major, minor) = packed(&mut rd)?;
    if major == 1 {
        if minor > 8 {
            return Err("an unsupported fixed attributes version".into());
        }
        let id = rd.uuid()?;
        let layer = rd.i32()?;
        let mut a = Attrs::new(id, layer);
        a.material = rd.i32()?;
        a.colour = rd.array()?;
        rd.skip(2 + 2 + 8 + 8 + 4)?;
        a.mode = rd.u8()?;
        a.colour_source = rd.u8()?;
        rd.u8()?;
        a.material_source = rd.u8()?;
        a.visible = a.mode & 0x0f != 1;
        let _ = (|| -> R<()> {
            a.name = rd.utf16()?;
            rd.utf16()?;
            if minor >= 1 {
                let n = rd.count(4, MAX_MEMBERS)?;
                rd.skip(n * 4)?;
            }
            if minor >= 2 {
                a.visible = rd.bool()?;
            }
            Ok(())
        })();
        return Ok(a);
    }
    if major != 2 {
        return Err("an unsupported attributes version".into());
    }
    let id = rd.uuid()?;
    let layer = rd.i32()?;
    let mut a = Attrs::new(id, layer);
    let mut last = 0u8;
    // Items come in ascending order, each with a value of its own width; an
    // item this reader does not need ends the reading.
    let _ = (|| -> R<()> {
        while rd.remaining() > 0 {
            let item = rd.u8()?;
            if item == 0 || item <= last || item > 16 {
                return Ok(());
            }
            last = item;
            match item {
                1 => a.name = rd.utf16()?,
                2 => {
                    rd.utf16()?;
                }
                3 => {
                    rd.i32()?;
                }
                4 => a.material = rd.i32()?,
                5 => {
                    let c = chunk_at(env.data, rd.pos(), rd.end(), env.ar)?;
                    rd.skip(c.next - rd.pos())?;
                }
                6 => a.colour = rd.array()?,
                7 => {
                    rd.skip(4)?;
                }
                8 => {
                    rd.f64()?;
                }
                9 | 14 | 15 | 17 => {
                    rd.u8()?;
                }
                10 => {
                    rd.i32()?;
                }
                11 => a.visible = rd.bool()?,
                12 => a.mode = rd.u8()?,
                13 => a.colour_source = rd.u8()?,
                16 => a.material_source = rd.u8()?,
                _ => return Ok(()),
            }
        }
        Ok(())
    })();
    Ok(a)
}

fn members(rd: &mut Rd<'_>) -> R<Vec<Uuid>> {
    let n = rd.count(16, MAX_MEMBERS)?;
    (0..n).map(|_| rd.uuid()).collect()
}

fn definition(env: &Env<'_>, rec: &Chunk) -> R<Definition> {
    let (class, _) = class_at(env.data, rec.body.start, rec.body.end, env.ar)?;
    if class.id != INSTANCE_DEFINITION {
        return Err("the class is not an instance definition".into());
    }
    let first = env.data.get(class.data.start).copied().unwrap_or(0);
    if first != 0 {
        // The version 5 layout: a packed version, the id, the members, the
        // name.
        let mut rd = Rd::new(env.data, class.data)?;
        let (major, minor) = packed(&mut rd)?;
        if major != 1 || minor < 6 {
            return Err("an unsupported instance definition version".into());
        }
        let id = rd.uuid()?;
        let members = members(&mut rd)?;
        let name = rd.utf16().unwrap_or_default();
        return Ok(Definition { id, members, name });
    }
    let outer = chunk_at(env.data, class.data.start, class.data.end, env.ar)?;
    if outer.typecode != ANONYMOUS || outer.short {
        return Err("an instance definition without its anonymous chunk".into());
    }
    let mut rd = Rd::new(env.data, outer.body)?;
    let (major, minor) = (rd.i32()?, rd.i32()?);
    if major != 1 || minor < 0 {
        return Err("an unsupported instance definition version".into());
    }
    let (_, id, name) = component(env, &mut rd)?;
    rd.skip(4)?;
    let units = chunk_at(env.data, rd.pos(), rd.end(), env.ar)?;
    rd.skip(units.next - rd.pos())?;
    for _ in 0..3 {
        rd.utf16()?;
    }
    rd.bbox()?;
    let members = if rd.bool()? {
        members(&mut rd)?
    } else {
        Vec::new()
    };
    Ok(Definition { id, members, name })
}

/// The definition an instance reference names and where it places it, as a
/// row-major affine matrix.
pub fn reference(env: &Env<'_>, class: &Class) -> R<(Uuid, [[f64; 4]; 4])> {
    let mut rd = Rd::new(env.data, class.data.clone())?;
    let (major, _) = packed(&mut rd)?;
    if major != 1 {
        return Err("an unsupported instance reference version".into());
    }
    let id = rd.uuid()?;
    let mut m = [[0.0; 4]; 4];
    for row in &mut m {
        for v in row {
            *v = rd.f64()?;
        }
    }
    if m[3] != [0.0, 0.0, 0.0, 1.0] {
        return Err("an instance transform that is not affine".into());
    }
    Ok((id, m))
}

//! Composition of a layer into prims, and the opinions over them.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `stage.rs` and `layers.rs` (spec section
//! 8) and `usdc/layer.rs`'s ordering of children. The code was modified:
//! cadmpeg lifts a binary layer into the tree of a text layer and composes
//! text paths; this composes the crate's own spec tree through path indices.
//! A prim is the list of its *sites*, strong to weak: its own spec, the spec
//! of each selected variant, and the specs its `inherits`, `references` and
//! `payload` arcs name inside the same layer. An arc to another file is not
//! followed (a layer of a USDZ is read by itself), and is counted for the
//! provenance. Specializes, relocates, collection-based bindings and
//! instancing's prototypes are not composed: an instance reads like the prim
//! it would otherwise be.
//!
//! Paths are path indices of the layer. Paths an arc names are not mapped
//! into the namespace of the prim that composes them, so a binding inside
//! referenced content names the prototype's own material.

use super::cursor::{Budget, malformed};
use super::sections::{Layer, SPEC_PRIM, SPEC_VARIANT};
use super::value::{Datum, Values};
use iron_core::Result;
use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap, HashSet};

/// The most sites one prim may be composed of.
const MAX_SITES: usize = 4096;
/// The deepest chain of arcs followed from one prim.
const MAX_ARC_DEPTH: usize = 32;

/// What a read did not take from the layer, for the provenance.
#[derive(Debug, Default)]
pub(crate) struct Notes {
    /// Values of types this reader does not decode, by type.
    pub(crate) unread_values: BTreeMap<&'static str, usize>,
    /// Attributes with more than one time sample, of which the first is used.
    pub(crate) animated: usize,
    /// Assets that references and payloads name, with how often.
    pub(crate) external: BTreeMap<String, usize>,
    /// References to a layer's default prim.
    pub(crate) default_prim_references: usize,
    /// Variants a prim has that its selection does not choose.
    pub(crate) unselected_variants: usize,
    /// Prims skipped, by type.
    pub(crate) skipped_types: BTreeMap<String, usize>,
    /// Anything else, by what it is.
    pub(crate) other: BTreeMap<&'static str, usize>,
    /// Arc chains cut at the depth or site limit.
    pub(crate) cut_arcs: usize,
}

impl Notes {
    pub(crate) fn bump(&mut self, what: &'static str) {
        *self.other.entry(what).or_default() += 1;
    }
}

/// One source of opinions for a prim: a spec of the layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Site {
    pub(crate) path: usize,
    pub(crate) spec: usize,
}

/// A composed prim.
#[derive(Debug)]
pub(crate) struct Prim {
    pub(crate) name: String,
    /// Strong to weak.
    pub(crate) sites: Vec<Site>,
    /// The property specs by property name, strong to weak.
    props: HashMap<String, Vec<usize>>,
}

/// The value of an attribute: its default or its earliest sample.
#[derive(Debug)]
pub(crate) struct Attr {
    pub(crate) value: Datum,
}

/// A layer being composed.
pub(crate) struct Stage<'s, 'a> {
    pub(crate) layer: &'s Layer<'a>,
    values: Values<'s, 'a>,
    pub(crate) notes: RefCell<Notes>,
}

impl<'s, 'a> Stage<'s, 'a> {
    pub(crate) fn new(layer: &'s Layer<'a>, budget: &'s Budget) -> Self {
        Self {
            layer,
            values: Values::new(layer, budget),
            notes: RefCell::new(Notes::default()),
        }
    }

    /// The path of the pseudo-root.
    pub(crate) fn root(&self) -> Option<usize> {
        self.layer
            .paths
            .iter()
            .position(|p| matches!(p, Some(n) if n.parent.is_none()))
    }

    /// The value of field `name` of `spec`.
    pub(crate) fn field(&self, spec: usize, name: &str) -> Result<Option<Datum>> {
        match self.layer.field(spec, name) {
            Some(rep) => Ok(Some(self.values.unpack(rep)?)),
            None => Ok(None),
        }
    }

    /// A text field of a spec.
    pub(crate) fn field_text(&self, spec: usize, name: &str) -> Result<Option<String>> {
        Ok(self
            .field(spec, name)?
            .and_then(|d| d.text().map(str::to_owned)))
    }

    /// The text of path `path`, for names in notes.
    #[cfg(test)]
    pub(crate) fn path_text(&self, path: usize) -> String {
        let mut parts = Vec::new();
        let mut cur = Some(path);
        let mut guard = 0usize;
        while let Some(p) = cur {
            guard += 1;
            if guard > 4096 {
                parts.push("...".to_owned());
                break;
            }
            match self.layer.paths.get(p) {
                Some(Some(node)) if node.parent.is_some() => {
                    let e = self.layer.element(p).to_owned();
                    parts.push(if node.property { format!(".{e}") } else { e });
                    cur = node.parent;
                }
                _ => break,
            }
        }
        let mut out = String::new();
        for part in parts.iter().rev() {
            if !part.starts_with('.') && !part.starts_with('{') {
                out.push('/');
            }
            out.push_str(part);
        }
        if out.is_empty() {
            out.push('/');
        }
        out
    }

    // ---- composition --------------------------------------------------

    fn expand(
        &self,
        path: usize,
        selection: &[(String, String)],
        out: &mut Vec<Site>,
        seen: &mut HashSet<usize>,
        depth: usize,
    ) -> Result<()> {
        let Some(spec) = self.layer.spec_at(path) else {
            return Ok(());
        };
        if depth > MAX_ARC_DEPTH || out.len() >= MAX_SITES {
            self.notes.borrow_mut().cut_arcs += 1;
            return Ok(());
        }
        if !seen.insert(spec) {
            return Ok(());
        }
        out.push(Site { path, spec });
        let mut selection = selection.to_vec();
        if let Some(Datum::Selections(pairs)) = self.field(spec, "variantSelection")? {
            for (set, variant) in pairs {
                if !selection.iter().any(|(s, _)| *s == set) {
                    selection.push((set, variant));
                }
            }
        }
        if let Some(Datum::Paths(op)) = self.field(spec, "inherits")? {
            for target in op.apply(Vec::new()) {
                self.expand(target, &selection, out, seen, depth + 1)?;
            }
        }
        // Variants: the selected one of each set, and a count of the rest.
        let mut unselected = 0usize;
        let mut selected = Vec::new();
        for child in self.layer.children(path) {
            let Some(child_spec) = self.layer.spec_at(child) else {
                continue;
            };
            if self.layer.specs[child_spec].kind != SPEC_VARIANT {
                continue;
            }
            let element = self.layer.element(child);
            let chosen = selection.iter().any(|(set, variant)| {
                element
                    .strip_prefix('{')
                    .and_then(|e| e.strip_suffix('}'))
                    .and_then(|e| e.split_once('='))
                    .is_some_and(|(s, v)| s == set && v == variant)
            });
            if chosen {
                selected.push(child);
            } else {
                unselected += 1;
            }
        }
        self.notes.borrow_mut().unselected_variants += unselected;
        for child in selected {
            self.expand(child, &selection, out, seen, depth + 1)?;
        }
        for arc in ["references", "payload"] {
            if let Some(Datum::References(op)) = self.field(spec, arc)? {
                for reference in op.apply(Vec::new()) {
                    if !reference.asset.is_empty() {
                        *self
                            .notes
                            .borrow_mut()
                            .external
                            .entry(reference.asset)
                            .or_default() += 1;
                    } else if let Some(target) = reference.prim {
                        self.expand(target, &selection, out, seen, depth + 1)?;
                    } else {
                        self.notes.borrow_mut().default_prim_references += 1;
                    }
                }
            }
        }
        Ok(())
    }

    /// The prim composed from the specs at `paths`, strong to weak.
    pub(crate) fn compose(&self, paths: &[usize]) -> Result<Prim> {
        let mut sites = Vec::new();
        let mut seen = HashSet::new();
        for path in paths {
            self.expand(*path, &[], &mut sites, &mut seen, 0)?;
        }
        let name = paths
            .first()
            .map_or_else(String::new, |p| self.layer.element(*p).to_owned());
        let mut props: HashMap<String, Vec<usize>> = HashMap::new();
        for site in &sites {
            for child in self.layer.children(site.path) {
                if !self.layer.is_property(child) {
                    continue;
                }
                if let Some(spec) = self.layer.spec_at(child) {
                    props
                        .entry(self.layer.element(child).to_owned())
                        .or_default()
                        .push(spec);
                }
            }
        }
        Ok(Prim { name, sites, props })
    }

    /// Whether the prim is defined (a `def`, not a class or only overs).
    pub(crate) fn is_defined(&self, prim: &Prim) -> Result<bool> {
        let mut defined = false;
        for (i, site) in prim.sites.iter().enumerate() {
            if self.layer.specs[site.spec].kind != SPEC_PRIM {
                continue;
            }
            match self.field(site.spec, "specifier")? {
                Some(Datum::Specifier(0)) => defined = true,
                Some(Datum::Specifier(2)) if i == 0 => return Ok(false),
                _ => {}
            }
        }
        Ok(defined)
    }

    /// The type name of the prim: the strongest that is not empty.
    pub(crate) fn type_name(&self, prim: &Prim) -> Result<Option<String>> {
        for site in &prim.sites {
            if let Some(name) = self.field_text(site.spec, "typeName")?
                && !name.is_empty()
            {
                return Ok(Some(name));
            }
        }
        Ok(None)
    }

    /// The prim-level field `name`, from the strongest site that has it.
    pub(crate) fn prim_field(&self, prim: &Prim, name: &str) -> Result<Option<Datum>> {
        for site in &prim.sites {
            if let Some(datum) = self.field(site.spec, name)? {
                return Ok(Some(datum));
            }
        }
        Ok(None)
    }

    /// The child prims of `prim`: for each name, the paths of its specs,
    /// strong to weak, in the order the layer authors them.
    pub(crate) fn children(&self, prim: &Prim) -> Result<Vec<(String, Vec<usize>)>> {
        let mut order: Vec<String> = Vec::new();
        let mut by_name: HashMap<String, Vec<usize>> = HashMap::new();
        for site in &prim.sites {
            let mut here: Vec<(String, usize)> = Vec::new();
            for child in self.layer.children(site.path) {
                let Some(spec) = self.layer.spec_at(child) else {
                    continue;
                };
                if self.layer.specs[spec].kind == SPEC_PRIM && !self.layer.is_property(child) {
                    here.push((self.layer.element(child).to_owned(), child));
                }
            }
            if here.is_empty() {
                continue;
            }
            // The order the spec states, then the rest as the table has them.
            if let Some(Datum::Text(names)) = self.field(site.spec, "primChildren")? {
                let mut position: HashMap<&str, usize> = HashMap::new();
                for (i, n) in names.iter().enumerate() {
                    position.entry(n.as_str()).or_insert(i);
                }
                here.sort_by_key(|(n, _)| position.get(n.as_str()).copied().unwrap_or(usize::MAX));
            }
            for (name, path) in here {
                let entry = by_name.entry(name.clone()).or_default();
                if entry.is_empty() {
                    order.push(name);
                }
                entry.push(path);
            }
        }
        Ok(order
            .into_iter()
            .map(|name| {
                let paths = by_name.remove(&name).unwrap_or_default();
                (name, paths)
            })
            .collect())
    }

    // ---- properties ---------------------------------------------------

    /// Whether the prim has a property `name`.
    pub(crate) fn has_property(&self, prim: &Prim, name: &str) -> bool {
        prim.props.contains_key(name)
    }

    /// The names of the prim's properties.
    pub(crate) fn property_names<'p>(&self, prim: &'p Prim) -> impl Iterator<Item = &'p str> {
        prim.props.keys().map(String::as_str)
    }

    /// The value of attribute `name`: its default, or its earliest time
    /// sample. A value block, or no value, is `None`.
    pub(crate) fn attr(&self, prim: &Prim, name: &str) -> Result<Option<Attr>> {
        let Some(specs) = prim.props.get(name) else {
            return Ok(None);
        };
        for spec in specs {
            // Animation is not read: the default, or else the first sample.
            let samples = match self.field(*spec, "timeSamples")? {
                Some(Datum::Samples { count, first }) => {
                    if count > 1 {
                        self.notes.borrow_mut().animated += 1;
                    }
                    first.map(|b| *b)
                }
                _ => None,
            };
            let datum = self.field(*spec, "default")?.or(samples);
            match datum {
                None => continue,
                Some(Datum::Block) => return Ok(None),
                Some(Datum::Unread(what)) => {
                    *self
                        .notes
                        .borrow_mut()
                        .unread_values
                        .entry(what)
                        .or_default() += 1;
                    return Ok(None);
                }
                Some(value) => return Ok(Some(Attr { value })),
            }
        }
        Ok(None)
    }

    pub(crate) fn attr_reals(&self, prim: &Prim, name: &str) -> Result<Option<Vec<f64>>> {
        Ok(self.attr(prim, name)?.and_then(|a| a.value.numbers()))
    }

    pub(crate) fn attr_ints(&self, prim: &Prim, name: &str) -> Result<Option<Vec<i64>>> {
        Ok(self.attr(prim, name)?.and_then(|a| match a.value {
            Datum::Int(v) => Some(v),
            _ => None,
        }))
    }

    pub(crate) fn attr_text(&self, prim: &Prim, name: &str) -> Result<Option<String>> {
        Ok(self
            .attr(prim, name)?
            .and_then(|a| a.value.text().map(str::to_owned)))
    }

    pub(crate) fn attr_texts(&self, prim: &Prim, name: &str) -> Result<Option<Vec<String>>> {
        Ok(self.attr(prim, name)?.and_then(|a| match a.value {
            Datum::Text(v) => Some(v),
            _ => None,
        }))
    }

    /// Metadata `key` of attribute `name`, from the strongest spec that has
    /// it.
    pub(crate) fn attr_meta(&self, prim: &Prim, name: &str, key: &str) -> Result<Option<Datum>> {
        let Some(specs) = prim.props.get(name) else {
            return Ok(None);
        };
        for spec in specs {
            if let Some(datum) = self.field(*spec, key)? {
                return Ok(Some(datum));
            }
        }
        Ok(None)
    }

    /// The declared type of attribute `name`.
    pub(crate) fn attr_type(&self, prim: &Prim, name: &str) -> Result<Option<String>> {
        Ok(self
            .attr_meta(prim, name, "typeName")?
            .and_then(|d| d.text().map(str::to_owned)))
    }

    /// A list-operation property (`targetPaths` of a relationship,
    /// `connectionPaths` of an attribute), the operations of the weakest site
    /// applied first.
    fn path_list(&self, prim: &Prim, name: &str, field: &str) -> Result<Vec<usize>> {
        let Some(specs) = prim.props.get(name) else {
            return Ok(Vec::new());
        };
        let mut list = Vec::new();
        for spec in specs.iter().rev() {
            if let Some(Datum::Paths(op)) = self.field(*spec, field)? {
                list = op.apply(list);
            }
        }
        Ok(list)
    }

    /// The targets of relationship `name`.
    pub(crate) fn targets(&self, prim: &Prim, name: &str) -> Result<Vec<usize>> {
        self.path_list(prim, name, "targetPaths")
    }

    /// The paths attribute `name` connects to.
    pub(crate) fn connections(&self, prim: &Prim, name: &str) -> Result<Vec<usize>> {
        self.path_list(prim, name, "connectionPaths")
    }

    /// The prim at path `path`, composed.
    pub(crate) fn prim_at(&self, path: usize) -> Result<Prim> {
        if self.layer.spec_at(path).is_none() {
            return Err(malformed("a path names no spec"));
        }
        self.compose(&[path])
    }
}

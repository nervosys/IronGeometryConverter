//! Tests written for this port (namespaces, entities, malformed input,
//! resource bounds, and a 3MF-shaped document).

use crate::xml::*;

const NS3MF: &str = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";

#[test]
fn default_and_prefixed_namespaces() {
    let doc = Document::parse(
        "<a xmlns='urn:d' xmlns:p='urn:p'><b/><p:c p:x='1' y='2'/><d xmlns=''/></a>",
    )
    .unwrap();
    let a = doc.root_element();
    assert_eq!(a.tag_name().namespace(), Some("urn:d"));
    let kids: Vec<_> = a.children().filter(|n| n.is_element()).collect();
    assert_eq!(kids[0].tag_name().namespace(), Some("urn:d"));
    assert_eq!(kids[1].tag_name().namespace(), Some("urn:p"));
    assert_eq!(kids[1].tag_name().name(), "c");
    // Upstream reports xmlns='' as an empty namespace string.
    assert_eq!(kids[2].tag_name().namespace().unwrap_or(""), "");
    assert_eq!(kids[1].attribute(("urn:p", "x")), Some("1"));
    // A plain `&str` matches on the local name regardless of namespace.
    assert_eq!(kids[1].attribute("x"), Some("1"));
    assert_eq!(kids[1].attribute(("urn:other", "x")), None);
    assert_eq!(kids[1].attribute("y"), Some("2"));
    assert!(kids[1].attributes().any(|a| a.name() == "x"));
}

#[test]
fn entities_and_char_refs() {
    let doc = Document::parse("<a t='&lt;&amp;&#65;&#x42;'>&quot;&apos;&gt;&#x1F600;</a>").unwrap();
    let a = doc.root_element();
    assert_eq!(a.attribute("t"), Some("<&AB"));
    assert_eq!(a.text(), Some("\"'>\u{1F600}"));
    assert!(Document::parse("<a>&nope;</a>").is_err());
    assert!(Document::parse("<a>&#0;</a>").is_err());
    // Upstream substitutes U+FFFD for code points that are not chars.
    let d = Document::parse("<a>&#xD800;</a>").unwrap();
    assert_eq!(d.root_element().text(), Some("\u{FFFD}"));
}

#[test]
fn cdata_comments_pi() {
    let doc =
        Document::parse("<?xml version='1.0'?><a><![CDATA[<x>&]]><!--c--><?pi d?></a>").unwrap();
    let a = doc.root_element();
    assert_eq!(a.text(), Some("<x>&"));
    assert!(a.children().any(|n| n.is_comment()));
    assert!(a.children().any(|n| n.is_pi()));
}

#[test]
fn attribute_normalisation() {
    let doc = Document::parse("<a v='x\ty\nz'/>").unwrap();
    assert_eq!(doc.root_element().attribute("v"), Some("x y z"));
}

#[test]
fn malformed_documents_error_with_positions() {
    for bad in [
        "<a><b></a>",
        "<a>",
        "<a></b>",
        "<a x=1/>",
        "<a x='1' x='2'/>",
        "<a x='1",
        "",
        "text",
        "<a/><b/>",
        "<a b/>",
        "<p:a/>",
        "<a>&#",
    ] {
        let e = Document::parse(bad).expect_err(bad);
        let pos = e.pos();
        assert!(pos.row >= 1 && pos.col >= 1, "{bad}: {pos:?}");
        assert!(!e.to_string().is_empty());
    }
    let e = Document::parse("<a>\n  <b x='1' x='2'/>\n</a>").unwrap_err();
    assert!(matches!(e, Error::DuplicatedAttribute(_, _)));
    assert_eq!(e.pos().row, 2);
    let _: &dyn std::error::Error = &e;
}

#[test]
fn dtd_rejected_by_default() {
    let text = "<!DOCTYPE a [<!ENTITY e 'v'>]><a>&e;</a>";
    assert!(matches!(Document::parse(text), Err(Error::DtdDetected)));
    let opt = ParsingOptions {
        allow_dtd: true,
        ..Default::default()
    };
    let doc = Document::parse_with_options(text, opt).unwrap();
    assert_eq!(doc.root_element().text(), Some("v"));
}

#[test]
fn billion_laughs_is_bounded() {
    let mut t = String::from("<!DOCTYPE l [<!ENTITY a0 'lol'>");
    for i in 1..=9 {
        let p = i - 1;
        let body = format!("&a{p};").repeat(10);
        t.push_str(&format!("<!ENTITY a{i} '{body}'>"));
    }
    t.push_str("]><l>&a9;</l>");
    let opt = ParsingOptions {
        allow_dtd: true,
        ..Default::default()
    };
    assert!(Document::parse_with_options(&t, opt).is_err());
}

#[test]
fn node_limit() {
    let opt = ParsingOptions {
        nodes_limit: 5,
        ..Default::default()
    };
    let r = Document::parse_with_options("<a><b/><b/><b/><b/><b/><b/></a>", opt);
    assert!(matches!(r, Err(Error::NodesLimitReached)));
}

#[test]
fn deep_nesting_on_small_stack() {
    let depth = 100_000;
    let text = format!("{}{}", "<a>".repeat(depth), "</a>".repeat(depth));
    std::thread::Builder::new()
        .stack_size(256 * 1024)
        .spawn(move || {
            let doc = Document::parse(&text).unwrap();
            assert_eq!(doc.descendants().count(), depth + 1);
            drop(doc);
        })
        .unwrap()
        .join()
        .unwrap();
}

#[test]
fn garbage_never_panics() {
    let mut seed = 0x1234_5678_u32;
    let alphabet: Vec<char> = "<>/=&;#!?-[]'\" \nab:xmlns".chars().collect();
    for _ in 0..3000 {
        let mut s = String::new();
        for _ in 0..40 {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            s.push(alphabet[(seed >> 16) as usize % alphabet.len()]);
        }
        let _ = Document::parse(&s);
    }
}

#[test]
fn threemf_like_navigation() {
    let text = format!(
        "<?xml version='1.0' encoding='UTF-8'?>\n<model xmlns=\"{NS3MF}\" unit=\"millimeter\">\n\
         <metadata name=\"Title\">Cube</metadata>\n<resources><object id=\"1\" type=\"model\"><mesh>\
         <vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/></vertices>\
         <triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources>\
         <build><item objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 0 0 0\"/></build></model>"
    );
    let doc = Document::parse(&text).unwrap();
    let root = doc.root_element();
    assert_eq!(root.tag_name().name(), "model");
    assert_eq!(root.tag_name().namespace(), Some(NS3MF));
    assert_eq!(root.attribute("unit"), Some("millimeter"));
    let meta = root
        .children()
        .find(|c| c.is_element() && c.tag_name().name() == "metadata")
        .unwrap();
    assert_eq!(meta.attribute("name"), Some("Title"));
    assert_eq!(meta.text(), Some("Cube"));
    let resources = root
        .children()
        .find(|c| c.has_tag_name("resources"))
        .unwrap();
    let object = resources.children().find(Node::is_element).unwrap();
    assert_eq!(
        object.attribute("id").and_then(|s| s.parse::<u32>().ok()),
        Some(1)
    );
    let verts = object
        .descendants()
        .find(|n| n.has_tag_name("vertices"))
        .unwrap();
    assert_eq!(verts.children().filter(Node::is_element).count(), 3);
    assert_eq!(
        doc.descendants()
            .filter(|n| n.has_tag_name("triangle"))
            .count(),
        1
    );
    assert!(verts.parent().is_some());
    assert!(verts.first_child().is_some());
    assert!(verts.next_sibling().is_some());
}

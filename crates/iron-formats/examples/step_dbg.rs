fn main() {
    let path = std::env::args().nth(1).unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    let file = iron_formats::step::parse(&text).unwrap();
    println!("entities: {}", file.entities.len());
    for e in file.entities.values() {
        if e.kind.contains("UNIT") {
            println!("{} = {} {:?}", e.id, e.kind, e.args);
        }
    }
    println!("unit = {:?}", file.length_unit());
}
